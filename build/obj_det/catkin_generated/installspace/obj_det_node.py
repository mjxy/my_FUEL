#!/usr/bin/env python3
"""
obj_det_node - 语义中心检测节点

系统架构：
1. Data Ingestion Thread（高频，轻量，无智能）
   - 频率：15 Hz
   - 功能：接收传感器数据（使用 DataInput 容器）
   - 输出：数据进入 RawQueue

2. Processing Thread（语义 + 几何处理 + TargetManager更新）
   - 功能：从 RawQueue 提取数据，执行语义检测 + 几何处理
   - 流程：语义检测（GroundingDINO）→ 点云生成（objCenterSelector）→ TargetManager更新
   - 输出：cache_table.txt 和 fact_table.txt

优化说明：
- 原本分离的语义线程和几何线程已合并
- 移除了 Local/Global Map 路线，只保留 TargetManager 路线
- 原因：语义检测是瓶颈（100-500ms），几何处理很快（10-50ms）
- 合并后减少了线程同步开销和队列内存占用

数据格式：
- 使用 DataInput 容器（来自 types.py）标准化所有输入数据
- DataInput 包含：idx, time_stamp, color, depth, color_name, intrinsics, pose
"""

# 启用段错误追踪（必须在最开始）
import faulthandler
faulthandler.enable()

import os
import sys
import time
import threading
import numpy as np
import cv2
import torch
from pathlib import Path

import rospy
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Int32, String, Bool
from geometry_msgs.msg import PoseStamped
from obj_det.msg import Target, TargetArray
from obj_det.srv import RequestDecision, RequestDecisionResponse
from std_srvs.srv import Trigger, TriggerResponse
# Ensure local script directory is importable when launched via catkin stub
SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))


# 导入自定义模块
# 关键：SemanticDetector必须在ROSDataIngestion之前导入
# 因为GroundingDINO和scipy存在导入顺序冲突
# 参考：SEGFAULT_FIX_SUMMARY.md
from mytypes import DataInput
from AsyncBuffer import AsyncBuffer
from SemanticDetector import SemanticDetector  # 必须先导入
from ROSDataIngestion import ROSDataIngestion  # 后导入（包含scipy）
from objCenterSelector import objCenterSelector
from targetManager import TargetManager


# 启用显存自动释放
torch.cuda.empty_cache()

# 启用混合精度推理（减少显存占用）
torch.backends.cudnn.benchmark = True
torch.backends.cuda.matmul.allow_tf32 = True
torch.backends.cudnn.allow_tf32 = True

class ObjDetNode:
    """
    语义中心检测节点主类
    
    架构（已优化）：
    1. Data Ingestion Thread - 接收 ROS 数据
    2. Processing Thread - 语义检测 + 几何处理 + TargetManager更新
    
    优化说明：
    - 原本的语义线程和几何线程已合并为一个处理线程
    - 移除了 Local/Global Map 路线，只保留 TargetManager 路线
    - 输出 cache_table 和 fact_table
    """

    def __init__(self, config):
        """
        初始化节点

        Args:
            config: 配置字典，包含所有参数
        """
        self.config = config
        
        # 工作模式控制：只有接收到 /target_mode 且值不为0时才开始工作
        self.target_mode = 0
        self.work_enabled = False
        self.target_mode_lock = threading.Lock()
        
        # 订阅 /target_mode 话题
        self.target_mode_sub = rospy.Subscriber(
            '/target_mode', 
            Int32, 
            self._target_mode_callback,
            queue_size=1
        )
        
        # 检测状态发布器
        self.detection_status_pub = rospy.Publisher(
            '/detection_status',
            Bool,
            queue_size=1
        )
        self.detection_status = False
        self.detection_status_lock = threading.Lock()
        
        # Fact_Table 发布器（用于 target_mode != 1/2）
        self.fact_table_pub = rospy.Publisher(
            '/fact_table',
            TargetArray,
            queue_size=1
        )
        
        # Goal_View 发布器（用于 target_mode == 1/2）
        self.goal_view_pub = rospy.Publisher(
            '/goal_view',
            PoseStamped,
            queue_size=1
        )
        
        # Goal_View 定时发布器（在结束流程后启动）
        self.goal_view_timer = None
        self.goal_view_publish_rate = 2.0  # Hz
        self.best_goal_pose = None  # 存储最优观测位姿
        self.best_goal_pose_lock = threading.Lock()
        
        # 模型就绪状态（用于启动同步）
        self.model_ready = False
        self.model_ready_event = threading.Event()

        # Target manager placeholder，确保定时器回调引用存在
        self.target_manager = None
        
        # 结束待定状态
        self.pending_finish = False
        self.pending_finish_lock = threading.Lock()
        
        # 初始化异步缓存队列（只需要 RawQueue，不再需要 SemanticQueue）
        # 增大队列容量以支持慢速处理，避免丢帧
        # 计算：25Hz × 120秒 = 3000 帧（可存储 2 分钟数据）
        self.buffer = AsyncBuffer(
            raw_maxlen=config.get('raw_queue_maxlen', 3000),
            semantic_maxlen=0,  # 不再使用 SemanticQueue
            drop_oldest=config.get('drop_oldest', False)  # 关闭丢弃策略，保证不漏帧
        )

        # 在线模式：ROS订阅器负责将同步后的数据推送到 RawQueue
        self.ros_data_ingestion = ROSDataIngestion(config, self.buffer)
        
        # 读取 GroundingDINO 模型配置/权重路径（优先参数服务器）
        default_dino_config = config.get('groundingdino_config')
        default_dino_ckpt = config.get('groundingdino_checkpoint')
        self.dino_config_path = rospy.get_param('~groundingdino_config', default_dino_config)
        self.dino_checkpoint_path = rospy.get_param('~groundingdino_checkpoint', default_dino_ckpt)

        if not self.dino_config_path or not self.dino_checkpoint_path:
            raise ValueError(
                "[ObjDetNode] GroundingDINO config/checkpoint path missing; "
                "ensure parameters '~groundingdino_config' and '~groundingdino_checkpoint' are set."
            )

        print(
            "[ObjDetNode] Using GroundingDINO paths:\n"
            f"  config: {self.dino_config_path}\n"
            f"  checkpoint: {self.dino_checkpoint_path}"
        )

        # 初始化语义检测器（无SAM版本）
        print("\n[Init] Loading SemanticDetector model...")
        self.semantic_detector = SemanticDetector(
            config_path=self.dino_config_path,
            checkpoint_path=self.dino_checkpoint_path,
            box_threshold=config.get('box_threshold', 0.35),
            text_threshold=config.get('text_threshold', 0.30)
        )
        print("[Init] SemanticDetector model loaded successfully")
        
        # 标记模型已就绪
        self.model_ready = True
        self.model_ready_event.set()
        print("[Init] ✓ Model ready, can accept sensor data now")
        
        self.obj_center_selector = objCenterSelector(config.get('seman'))
        
        self.target_manager = TargetManager(
            d_merge=config.get('d_merge', 1.0),
            n_valid=config.get('n_valid', 5),
            ema_alpha=config.get('ema_alpha', 0.3)
        )

        # 定时器：确保 target_manager 初始化完成后才创建
        self.status_publish_rate = 2.0  # Hz
        self.fact_table_publish_rate = 2.0  # Hz
        self._status_timer = rospy.Timer(
            rospy.Duration(1.0 / self.status_publish_rate),
            self._publish_detection_status_callback
        )
        self._fact_table_timer = rospy.Timer(
            rospy.Duration(1.0 / self.fact_table_publish_rate),
            self._publish_fact_table_callback
        )
        
        # ROS 服务
        # 1. Service Server: 提供模型就绪状态查询
        self.ready_service = rospy.Service(
            '/obj_det/wait_ready',
            Trigger,
            self._handle_wait_ready
        )
        print("[Init] ✓ Service '/obj_det/wait_ready' created")
        
        # 2. Service Client: 请求 dataset 节点决策（延迟初始化）
        self.decision_client = None
        print("[Init] Service client '/uav/request_decision' will be created on demand")

        self.auto_shutdown_when_idle = bool(config.get('auto_shutdown_when_idle', False))

        # RViz visualization
        self.rviz_enabled = bool(config.get('rviz_enabled', True))
        self.rviz_frame_id = config.get('rviz_frame_id', 'map')
        self.rviz_publish_rate = float(config.get('rviz_publish_rate', 2.0))
        self.rviz_sphere_scale = float(config.get('rviz_sphere_scale', 0.15))
        self.rviz_cache_max_points = int(config.get('rviz_cache_max_points', 200))
        self.rviz_fact_color = config.get('rviz_fact_color', (1.0, 0.0, 0.0, 0.9))
        self.rviz_cache_color = config.get('rviz_cache_color', (0.0, 0.4, 1.0, 0.5))
        self.rviz_marker_pub = None
        self._rviz_timer = None
        if self.rviz_enabled:
            if not rospy.core.is_initialized():
                print(
                    "[ObjDetNode] rviz_enabled=True but rospy is not initialized; "
                    "skipping RViz publishers/timers."
                )
                self.rviz_enabled = False
            else:
                try:
                    self.rviz_marker_pub = rospy.Publisher(
                        'fact_cache_markers', MarkerArray, queue_size=1
                    )
                except Exception as exc:
                    print(
                        f"[ObjDetNode] Failed to create RViz publisher: {exc}. "
                        "Disabling RViz visualization."
                    )
                    self.rviz_enabled = False
                else:
                    if self.rviz_publish_rate > 0:
                        self._rviz_timer = rospy.Timer(
                            rospy.Duration(1.0 / self.rviz_publish_rate),
                            self.publish_rviz_markers,
                        )
        
        # 从 CSV 文件读取目标物体名称
        target_info_path = config.get('target_info_path', '/home/muye/catkin_ws/FUEL9/src/data/target/target_info.csv')
        self.target_label = self._read_target_from_csv(target_info_path)
        
        if not self.target_label:
            print(f"[Init] ✗ Failed to read target from CSV, using default: 'chair'")
            self.target_label = 'chair'
        else:
            print(f"[Init] ✓ Target object loaded from CSV: '{self.target_label}'")
        
        # 提前停止配置
        self.stop_on_first_valid = config.get('stop_on_first_valid', False)
        self.min_valid_confidence = config.get('min_valid_confidence', 0.0)
        
        # 输出目录
        self.output_dir = config.get('output_dir', './output')
        self.detection_output_dir = os.path.join(self.output_dir, 'detections')
        self.mask_output_dir = os.path.join(self.output_dir, 'masks')
        os.makedirs(self.detection_output_dir, exist_ok=True)
        os.makedirs(self.mask_output_dir, exist_ok=True)
        
        # 线程控制
        self.running = True
        self.threads = []
        
        # 线程完成标志
        self.ingestion_finished = False
        self.processing_finished = False
        
        # 统计信息
        self.stats = {
            'ingested_frames': 0,
            'processed_frames': 0,
            'detections': 0,
            'observations_generated': 0
        }
        self.stats_lock = threading.Lock()
        
        # 首个有效目标信息
        self.first_valid_goal = None
        self.first_valid_frame_data = None
        
        print(f"\nObjDetNode initialized:")
        print(f"  Mode: ONLINE")
        print(f"  Architecture: 2 threads (Data Ingestion + Processing)")
        print(f"  Output: cache_table + fact_table/goal_view (mode-dependent)")
        print(f"  RGB topic: {config.get('rgb_topic', 'N/A')}")
        print(f"  Depth topic: {config.get('depth_topic', 'N/A')}")
        print(f"  Pose topic: {config.get('pose_topic', 'N/A')}")
        print(f"  Target mode topic: /target_mode")
        print(f"  Detection status topic: /detection_status (published at {self.status_publish_rate} Hz)")
        print(f"  Fact table topic: /fact_table (published at {self.fact_table_publish_rate} Hz, mode != 1/2)")
        print(f"  Goal view topic: /goal_view (published on finish, mode == 1/2)")
        print(f"  Target label: {self.target_label}")
        print(f"  Stop on first valid: {self.stop_on_first_valid}")
        if self.stop_on_first_valid:
            print(f"  Min valid confidence: {self.min_valid_confidence}")
        print(f"  Output directory: {self.output_dir}")
        print(f"\n  ⚠️  Workflow gates:")
        print(f"      1. Wait for /target_mode != 0 (REQUIRED)")
        print(f"      Target object loaded from CSV: {self.target_label}")

    def _target_mode_callback(self, msg):
        """
        /target_mode 话题回调函数
        
        当接收到 target_mode != 0 时，启用工作模式
        当在结束待定状态时：
        - target_mode 从1变成2（或从2变成1）：清空结果，重新开始检测
        - target_mode 变成0：关闭节点
        """
        with self.target_mode_lock:
            old_mode = self.target_mode
            self.target_mode = msg.data
            
            # 检查是否在结束待定状态
            with self.pending_finish_lock:
                is_pending = self.pending_finish
            
            if is_pending:
                # 在结束待定状态下的模式切换处理
                if self.target_mode == 0:
                    # 模式变为0：立即关闭节点
                    print(f"\n{'='*80}")
                    print(f"[Target Mode] Received target_mode = 0 in finish state")
                    print(f"[Target Mode] Shutting down node...")
                    print(f"{'='*80}\n")
                    self.running = False
                    try:
                        rospy.signal_shutdown("target_mode=0 received")
                    except Exception:
                        pass
                elif (old_mode == 1 and self.target_mode == 2) or (old_mode == 2 and self.target_mode == 1):
                    # 模式从1变成2，或从2变成1：重新开始检测
                    print(f"\n{'='*80}")
                    print(f"[Target Mode] Mode changed: {old_mode} → {self.target_mode}")
                    print(f"[Target Mode] Restarting detection...")
                    print(f"{'='*80}\n")
                    self._restart_detection()
                return
            
            # 正常工作模式的处理
            if self.target_mode != 0 and not self.work_enabled:
                self.work_enabled = True
                print(f"\n{'='*80}")
                print(f"[Target Mode] Received target_mode = {self.target_mode}")
                print(f"[Target Mode] ✓ Work mode ENABLED! Starting detection...")
                print(f"{'='*80}\n")
            elif self.target_mode == 0 and self.work_enabled:
                print(f"\n[Target Mode] Received target_mode = 0, work mode disabled")
                self.work_enabled = False

    def _read_target_from_csv(self, csv_path):
        """
        从 CSV 文件读取首个 completed=False 的目标物体名称
        
        Args:
            csv_path: CSV 文件路径
            
        Returns:
            str: 目标物体名称，如果未找到则返回 None
        """
        import csv
        
        if not os.path.exists(csv_path):
            print(f"[CSV] ✗ CSV file not found: {csv_path}")
            return None
        
        try:
            with open(csv_path, 'r') as f:
                reader = csv.DictReader(f)
                for row in reader:
                    # 检查 completed 列是否为 False
                    completed = row.get('completed', '').strip().lower()
                    if completed == 'false':
                        target_object = row.get('target_object', '').strip()
                        if target_object:
                            print(f"[CSV] ✓ Found target with completed=False: '{target_object}'")
                            print(f"[CSV]   seq={row.get('seq')}, target_region_id={row.get('target_region_id')}")
                            return target_object
            
            print(f"[CSV] ✗ No target with completed=False found in {csv_path}")
            return None
        except Exception as e:
            print(f"[CSV] ✗ Error reading CSV file: {e}")
            return None
    
    def _handle_wait_ready(self, req):
        """
        处理 /obj_det/wait_ready 服务请求
        
        如果模型未加载完成，阻塞等待（最多30秒）
        """
        if not self.model_ready:
            print("[Service] dataset_ros_publisher_node is waiting for model to load...")
            success = self.model_ready_event.wait(timeout=30.0)
            if not success:
                print("[Service] ✗ Model loading timeout (30s)")
                return TriggerResponse(
                    success=False,
                    message="Model loading timeout after 30 seconds"
                )
        
        print("[Service] ✓ Model ready, responding to dataset_ros_publisher_node")
        return TriggerResponse(
            success=True,
            message="Model loaded and ready to accept sensor data"
        )
    
    def _request_decision_from_dataset(self, best_pose):
        """
        调用 dataset_ros_publisher_node 的服务请求决策
        
        Args:
            best_pose: 最佳观测位姿字典，如果为 None 表示检测失败
            
        Returns:
            0 = SHUTDOWN, 1 = RESTART
        """
        # 延迟初始化 Service Client
        if self.decision_client is None:
            try:
                self.decision_client = rospy.ServiceProxy(
                    '/uav/request_decision',
                    RequestDecision
                )
                print("[Service] Created service client '/uav/request_decision'")
            except Exception as e:
                print(f"[Service] Failed to create service client: {e}")
                return 0  # 默认关闭
        
        # 构建消息
        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "map"
        
        target_msg = PoseStamped()
        target_msg.header.stamp = rospy.Time.now()
        target_msg.header.frame_id = "map"
        
        if best_pose is not None:
            # 检测成功：填充真实数据
            pose_msg.pose.position.x = best_pose['position'][0]
            pose_msg.pose.position.y = best_pose['position'][1]
            pose_msg.pose.position.z = best_pose['position'][2]
            pose_msg.pose.orientation.x = best_pose['quaternion'][0]
            pose_msg.pose.orientation.y = best_pose['quaternion'][1]
            pose_msg.pose.orientation.z = best_pose['quaternion'][2]
            pose_msg.pose.orientation.w = best_pose['quaternion'][3]
            
            target_msg.pose.position.x = best_pose['target_position'][0]
            target_msg.pose.position.y = best_pose['target_position'][1]
            target_msg.pose.position.z = best_pose['target_position'][2]
            target_msg.pose.orientation.x = 0.0
            target_msg.pose.orientation.y = 0.0
            target_msg.pose.orientation.z = 0.0
            target_msg.pose.orientation.w = 1.0
        else:
            # 检测失败：发送空值（全零）
            # pose_msg 和 target_msg 的所有字段都保持默认零值
            pass
        
        try:
            # 等待服务可用（最多5秒）
            print("[Service] Waiting for '/uav/request_decision' service...")
            rospy.wait_for_service('/uav/request_decision', timeout=5.0)
            
            # 调用服务
            print("[Service] Calling '/uav/request_decision' service...")
            if best_pose is not None:
                print(f"[Service] Sending best observation pose: ({best_pose['position'][0]:.3f}, "
                      f"{best_pose['position'][1]:.3f}, {best_pose['position'][2]:.3f})")
                print(f"[Service] Sending target position: ({best_pose['target_position'][0]:.3f}, "
                      f"{best_pose['target_position'][1]:.3f}, {best_pose['target_position'][2]:.3f})")
            else:
                print("[Service] Sending empty values (detection failed)")
            
            resp = self.decision_client(pose_msg, target_msg)
            
            decision_str = "RESTART" if resp.decision == 1 else "SHUTDOWN"
            print(f"[Service] ✓ Received decision from dataset node: {decision_str}")
            
            return resp.decision
            
        except rospy.ServiceException as e:
            print(f"[Service] ✗ Service call failed: {e}")
            return 0  # 默认关闭
        except rospy.ROSException:
            print("[Service] ✗ Service timeout (5s), defaulting to SHUTDOWN")
            return 0

    def _publish_detection_status_callback(self, event):
        """
        定时发布检测状态
        
        0 = 未检测到 valid 目标
        1 = 已检测到 valid 目标
        """
        with self.detection_status_lock:
            status_msg = Bool()
            status_msg.data = self.detection_status
            self.detection_status_pub.publish(status_msg)

    def _publish_fact_table_callback(self, event):
        """
        定时发布 Fact_Table（仅当 target_mode != 1/2 时）
        """
        if self.target_manager is None:
            return

        with self.target_mode_lock:
            mode = self.target_mode
        
        # 只在非搜索/确认模式下发布
        if mode == 1 or mode == 2:
            return
        
        # 构建 TargetArray 消息
        target_array = TargetArray()
        target_array.header.stamp = rospy.Time.now()
        target_array.header.frame_id = "map"
        
        for instance in self.target_manager.fact_table:
            target_msg = Target()
            target_msg.instance_id = instance.instance_id
            target_msg.position = [instance.x, instance.y, instance.z]
            # false = CANDIDATE, true = VALID
            from targetManager import InstanceState
            target_msg.is_valid = (instance.state == InstanceState.VALID)
            target_array.targets.append(target_msg)
        
        self.fact_table_pub.publish(target_array)

    def _check_idle_shutdown(self, context: str = "") -> bool:
        if (
            not self.auto_shutdown_when_idle
            or not self.running
        ):
            return False
        if not self.buffer.raw_is_empty():
            return False
        msg = "[ObjDetNode] RawQueue is empty"
        if context:
            msg += f" ({context})"
        print(msg + ". Initiating graceful shutdown...")
        self.running = False
        try:
            rospy.signal_shutdown("Queue drained")
        except Exception:
            pass
        return True

    def data_ingestion_thread(self):
        """
        Data Ingestion Thread（高频，轻量，无智能）
        
        功能：
        - 在线模式：ROS订阅器在后台运行，此线程仅监控状态
        """
        print("\n[Data Ingestion Thread] Started (ONLINE mode)")
        
        # ========== 启动ROS订阅器 ==========
        print("[Data Ingestion Thread] Starting ROS data ingestion...")
        self.ros_data_ingestion.start()
        
        # 在线模式下，线程保持运行直到节点关闭
        # ROS回调函数会在后台处理数据
        while self.running and not rospy.is_shutdown():
            time.sleep(1.0)
            
            # 定期打印统计信息
            if self.ros_data_ingestion:
                with self.stats_lock:
                    self.stats['ingested_frames'] = self.ros_data_ingestion.stats['received_frames']
        
        self.ingestion_finished = True
        print(f"[Data Ingestion Thread] Finished (ONLINE mode)")
        if self.ros_data_ingestion:
            self.ros_data_ingestion.print_statistics()

    def processing_thread(self):
        """
        统一的处理线程（语义检测 + 几何处理 + TargetManager更新）
        
        功能：
        - 持续从 RawQueue 提取数据（避免队列积压）
        - 等待 work_enabled 标志被设置后才开始处理
        - 执行语义检测（GroundingDINO）
        - 执行几何处理（objCenterSelector生成LocalObservation）
        - 更新 TargetManager（cache_table + fact_table）
        
        优化说明：
        - 移除了 Local/Global Map 路线
        - 只保留 TargetManager 路线用于输出 cache_table 和 fact_table
        - 不等待 work_enabled，持续清空队列避免积压和丢帧
        """
        print("\n[Processing Thread] Started (Semantic + Geometry + TargetManager)")
        print(f"[Processing Thread] Target object: '{self.target_label}'")
        print("[Processing Thread] Ready to process, waiting for work_enabled flag (target_mode != 0)...")
        
        frame_count = 0
        discarded_before_work = 0
        
        while self.running:
            
            # ========== 步骤1: 从 RawQueue 取数据 ==========
            data_input = self.buffer.pop_raw()
            
            if data_input is None:
                # 队列为空，检查是否应该退出
                if self.ingestion_finished:
                    # 数据输入已结束，检查是否还有未处理的数据
                    print(f"\n[Processing] Data ingestion finished, queue empty")
                    print(f"[Processing] Processed {frame_count} frames total")
                    
                    # 检查是否在等待 work_enabled
                    with self.target_mode_lock:
                        work_enabled = self.work_enabled
                    
                    if not work_enabled:
                        print(f"[Processing] ⚠️  Warning: Data ingestion finished but work_enabled=False")
                        print(f"[Processing] Discarded {discarded_before_work} frames waiting for target_mode")
                        print(f"[Processing] No detection was performed!")
                    
                    break
                    
                if self._check_idle_shutdown("processing thread"):
                    break
                    
                # 等待新数据（减少 CPU 占用）
                time.sleep(0.01)
                continue
            
            frame_count += 1
            
            # ========== 步骤1.5: 检查工作模式 ==========
            with self.target_mode_lock:
                work_enabled = self.work_enabled
            
            if not work_enabled:
                # 工作模式未启用，丢弃数据但继续循环（保持队列流动，避免积压）
                discarded_before_work += 1
                if discarded_before_work % 25 == 0:  # 每秒打印一次（25Hz）
                    queue_size = self.buffer.raw_size()
                    print(f"[Processing] Waiting for work mode... (discarded: {discarded_before_work}, queue: {queue_size})")
                continue
            
            # 首次启用工作模式
            if discarded_before_work > 0:
                print(f"\n[Processing] Work mode enabled! Discarded {discarded_before_work} frames before start.")
                print(f"[Processing] Starting processing from frame {frame_count}...")
                discarded_before_work = 0  # 重置计数器
            
            # 定期打印队列状态
            if frame_count % 10 == 0:
                queue_size = self.buffer.raw_size()
                print(f"[Processing] Progress: {frame_count} frames processed, queue size: {queue_size}")
            
            print(
                f"\n[Processing] Frame {frame_count} (timestamp: {data_input.time_stamp}, name: {data_input.color_name})"
            )
            
            # ========== 步骤2: 语义检测（耗时操作）==========
            semantic_result = self.semantic_detector.detect(
                data_input=data_input,
                target_label=self.target_label
            )
            
            bbox = semantic_result['bbox']
            confidence = semantic_result['confidence']
            
            # 如果没有检测到目标，跳过后续处理
            if bbox is None:
                print(f"[Processing] No detection, skipping frame")
                with self.stats_lock:
                    self.stats['processed_frames'] += 1
                continue
            
            # 记录检测成功
            with self.stats_lock:
                self.stats['detections'] += 1
            
            print(f"[Processing] Detected '{self.target_label}' with confidence {confidence:.3f}")
            
            # 可视化并保存检测结果
            self.semantic_detector.visualize_and_save(
                data_input=data_input,
                bbox=bbox,
                confidence=confidence,
                target_label=self.target_label,
                output_dir=self.detection_output_dir
            )
            
            # ========== 步骤3: 几何处理（快速操作）==========
            # 使用 objCenterSelector 生成 LocalObservation
            observations = self.obj_center_selector.compute_observations(
                bbox=bbox,
                confidence=confidence,
                rgb_image=data_input.color,
                depth_image=data_input.depth,
                pose=data_input.pose,
                timestamp=data_input.time_stamp,
                class_id=0,  # 单类别检测
                target_label=self.target_label,
                min_points_threshold=50,
                pcd_sample_ratio=0.5,
                dbscan_eps=0.08,
                dbscan_min_points=5,
                debug=False  # 设为 False 减少日志输出
            )
            
            # ========== 步骤4: 更新 TargetManager ==========
            if len(observations) > 0:
                with self.stats_lock:
                    self.stats['observations_generated'] += len(observations)
                
                print(f"[Processing] Generated {len(observations)} observations")
                
                # 添加到 TargetManager
                obs = observations[0]
                if obs.bbox is not None:
                    center_xyz = obs.bbox.get_center()
                    instance_id = self.target_manager.add_observation(
                        center_xyz=center_xyz,
                        confidence=confidence,
                        timestamp=data_input.time_stamp,
                        camera_pose=data_input.pose,  # 传递相机位姿
                        debug=False
                    )
                    print(f"[Processing] Added to TargetManager instance {instance_id}")
                    
                    # ========== 步骤5: 检查是否有首个VALID实例 ==========
                    if self.stop_on_first_valid:
                        valid_instance = self.target_manager.get_first_valid_instance()
                        if valid_instance is not None:
                            # 检查置信度是否满足要求
                            if valid_instance.confidence >= self.min_valid_confidence:
                                print(f"\n{'='*80}")
                                print(f"[Processing] ✓ Found FIRST VALID goal!")
                                print(f"  Instance ID: {valid_instance.instance_id}")
                                print(f"  Position: ({valid_instance.x:.3f}, {valid_instance.y:.3f}, {valid_instance.z:.3f})")
                                print(f"  Confidence: {valid_instance.confidence:.3f}")
                                print(f"  Seen count: {valid_instance.seen_count}")
                                print(f"{'='*80}\n")
                                
                                # 保存首个有效目标信息
                                self.first_valid_goal = valid_instance
                                self.first_valid_frame_data = {
                                    'data_input': data_input,
                                    'bbox': bbox,
                                    'confidence': confidence,
                                    'observation': obs
                                }
                                
                                # 更新检测状态
                                with self.detection_status_lock:
                                    self.detection_status = True
                                
                                # 立即进入结束流程
                                print(f"[Processing] Entering finish procedure...")
                                self.finish_procedure()
                                
                                # 停止处理（当前线程会在 _restart_detection 后自然退出）
                                print(f"[Processing] Current thread will exit, new thread will be created...")
                                self.processing_finished = True
                                return  # 直接返回，让线程退出
                    
                    # 检查是否有任何 VALID 实例（用于更新检测状态）
                    valid_instances = self.target_manager.get_valid_instances()
                    if len(valid_instances) > 0:
                        with self.detection_status_lock:
                            if not self.detection_status:
                                self.detection_status = True
                                print(f"[Processing] ✓ First VALID instance detected!")

            else:
                print(f"[Processing] No valid observations generated")
            
            # 更新处理帧数
            with self.stats_lock:
                self.stats['processed_frames'] += 1
        
        self.processing_finished = True
        print(f"\n[Processing Thread] Finished ({self.stats['processed_frames']} frames processed)")
        
        # 打印检测器统计信息
        self.semantic_detector.print_statistics()

    def start(self):
        """启动所有线程"""
        print("\n" + "=" * 80)
        print("Starting ObjDetNode...")
        print("=" * 80)

        # 创建并启动两个线程（已优化：合并了语义和几何处理）
        t1 = threading.Thread(target=self.data_ingestion_thread, name="DataIngestion")
        t2 = threading.Thread(target=self.processing_thread, name="Processing")
        
        self.threads = [t1, t2]
        
        for thread in self.threads:
            thread.start()
        
        print("\nAll threads started!")

    def publish_rviz_markers(self, event=None):
        if not self.rviz_enabled:
            return

        marker_array = MarkerArray()

        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        marker_array.markers.append(delete_all)

        now = rospy.Time.now()

        # Fact_Table -> red spheres
        fact = list(getattr(self.target_manager, 'fact_table', []) or [])
        for i, inst in enumerate(fact):
            m = Marker()
            m.header.frame_id = self.rviz_frame_id
            m.header.stamp = now
            m.ns = 'fact_table'
            m.id = int(getattr(inst, 'instance_id', i))
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.pose.position.x = float(getattr(inst, 'x', 0.0))
            m.pose.position.y = float(getattr(inst, 'y', 0.0))
            m.pose.position.z = float(getattr(inst, 'z', 0.0))
            m.scale.x = self.rviz_sphere_scale
            m.scale.y = self.rviz_sphere_scale
            m.scale.z = self.rviz_sphere_scale
            r, g, b, a = self.rviz_fact_color
            m.color.r = float(r)
            m.color.g = float(g)
            m.color.b = float(b)
            m.color.a = float(a)
            marker_array.markers.append(m)

        # Cache_Table -> blue spheres (use last N points)
        cache = list(getattr(self.target_manager, 'cache_table', []) or [])
        if self.rviz_cache_max_points > 0 and len(cache) > self.rviz_cache_max_points:
            cache = cache[-self.rviz_cache_max_points:]

        for j, obs in enumerate(cache):
            m = Marker()
            m.header.frame_id = self.rviz_frame_id
            m.header.stamp = now
            m.ns = 'cache_table'
            m.id = j
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.pose.position.x = float(getattr(obs, 'x', 0.0))
            m.pose.position.y = float(getattr(obs, 'y', 0.0))
            m.pose.position.z = float(getattr(obs, 'z', 0.0))
            m.scale.x = self.rviz_sphere_scale * 0.7
            m.scale.y = self.rviz_sphere_scale * 0.7
            m.scale.z = self.rviz_sphere_scale * 0.7
            r, g, b, a = self.rviz_cache_color
            m.color.r = float(r)
            m.color.g = float(g)
            m.color.b = float(b)
            m.color.a = float(a)
            marker_array.markers.append(m)

        self.rviz_marker_pub.publish(marker_array)

    def wait_for_completion(self):
        """等待所有线程完成"""
        print("\nWaiting for all threads to complete...")
        
        for thread in self.threads:
            thread.join()
        
        print("\nAll threads completed!")

    def finish_procedure(self):
        """
        检测成功后的专门结束流程
        
        功能：
        1. 关闭输入线程，清空队列，删除缓存信息
        2. 清空GPU和CPU相关缓存
        3. 保存结果信息到目标文件+终端输出
        4. 启动 goal_view 定时发布器，持续发布给其他节点
        5. 进入结束待定状态，等待：
           - Ctrl+C：退出
           - target_mode=0：退出
           - target_mode 从1变成2（或从2变成1）：重新开始检测
        """
        print("\n" + "=" * 80)
        print("🎯 FINISH PROCEDURE - Detection Successful!")
        print("=" * 80)
        
        # 设置结束待定状态
        with self.pending_finish_lock:
            self.pending_finish = True
        
        # ========== 步骤1: 关闭输入线程 ==========
        print("\n[Finish] Step 1: Stopping data ingestion...")
        if self.ros_data_ingestion:
            try:
                # 停止ROS订阅器
                self.ros_data_ingestion.stop()
                print("[Finish] ✓ ROS data ingestion stopped")
            except Exception as e:
                print(f"[Finish] Warning: Error stopping ROS ingestion: {e}")
        
        # ========== 步骤2: 清空队列和缓存信息 ==========
        print("\n[Finish] Step 2: Clearing queues and cache...")
        
        # 清空RawQueue
        raw_queue_size = self.buffer.raw_size()
        self.buffer.clear_raw_queue()
        print(f"[Finish] ✓ Cleared RawQueue ({raw_queue_size} frames discarded)")
        
        # 清空传感器数据缓存（如果有的话）
        if hasattr(self.ros_data_ingestion, 'clear_cache'):
            self.ros_data_ingestion.clear_cache()
            print("[Finish] ✓ Cleared sensor data cache")
        
        # ========== 步骤3: 清空GPU和CPU缓存 ==========
        print("\n[Finish] Step 3: Clearing GPU and CPU cache...")
        
        # 清空GPU缓存
        if torch.cuda.is_available():
            torch.cuda.empty_cache()
            torch.cuda.synchronize()
            print("[Finish] ✓ GPU cache cleared")
        
        # 清空语义检测器缓存
        if hasattr(self.semantic_detector, 'clear_cache'):
            self.semantic_detector.clear_cache()
        
        # 清空几何处理器缓存
        if hasattr(self.obj_center_selector, 'clear_cache'):
            self.obj_center_selector.clear_cache()
        
        print("[Finish] ✓ CPU cache cleared")
        
        # ========== 步骤4: 保存结果信息 ==========
        print("\n[Finish] Step 4: Saving results...")
        self.save_results()
        
        # ========== 步骤5: 打印统计信息 ==========
        print("\n[Finish] Step 5: Printing statistics...")
        self.print_final_statistics()
        
        # ========== 步骤6: 启动 goal_view 定时发布器 ==========
        print("\n[Finish] Step 6: Starting goal_view continuous publisher...")
        self._start_goal_view_publisher()
        
        # ========== 步骤7: 请求 dataset 节点决策 ==========
        print("\n[Finish] Step 7: Requesting decision from dataset_ros_publisher_node...")
        
        # 获取最佳观测位姿
        with self.best_goal_pose_lock:
            best_pose = self.best_goal_pose
        
        if best_pose is not None:
            # 调用服务请求决策
            decision = self._request_decision_from_dataset(best_pose)
            
            if decision == 1:  # RESTART
                print("[Finish] Decision: RESTART - Restarting detection...")
                # 注意：不要在这里设置 self.running = False
                # _restart_detection() 会处理线程停止和重启
                self._restart_detection()
                # 当前线程会在 _restart_detection() 返回后自然退出
                return
            else:  # SHUTDOWN
                print("[Finish] Decision: SHUTDOWN - Shutting down node...")
                # 立即关闭节点
                self.running = False
                try:
                    rospy.signal_shutdown("Detection completed, dataset node requested shutdown")
                except Exception as e:
                    print(f"[Finish] Warning: Error during shutdown: {e}")
                return
        else:
            print("[Finish] Warning: No best pose available, skipping decision request")
            # 没有位姿信息，默认关闭
            print("[Finish] Defaulting to SHUTDOWN...")
            self.running = False
            try:
                rospy.signal_shutdown("Detection completed, no valid pose")
            except Exception as e:
                print(f"[Finish] Warning: Error during shutdown: {e}")
            return

    def _restart_detection(self):
        """
        重新开始检测流程
        
        清空所有结果变量和资源，重新启动数据输入和处理
        """
        print("\n" + "=" * 80)
        print("🔄 RESTARTING DETECTION")
        print("=" * 80)
        
        # ========== 步骤0: 停止旧线程 ==========
        print("\n[Restart] Step 0: Stopping old threads...")
        self.running = False  # 先停止旧线程
        
        # 获取当前线程
        current_thread = threading.current_thread()
        
        # 等待旧线程结束（最多5秒），但跳过当前线程
        for thread in self.threads:
            if thread is current_thread:
                print(f"[Restart] Skipping current thread: {thread.name}")
                continue
            if thread.is_alive():
                print(f"[Restart] Waiting for thread {thread.name} to stop...")
                thread.join(timeout=5.0)
                if thread.is_alive():
                    print(f"[Restart] Warning: Thread {thread.name} did not stop in time")
                else:
                    print(f"[Restart] ✓ Thread {thread.name} stopped")
        
        print("[Restart] ✓ Old threads stopped (except current thread)")
        
        # ========== 步骤1: 停止 goal_view 定时发布器 ==========
        print("\n[Restart] Step 2: Stopping goal_view publisher...")
        if self.goal_view_timer is not None:
            try:
                self.goal_view_timer.shutdown()
                self.goal_view_timer = None
                print("[Restart] ✓ goal_view publisher stopped")
            except Exception as e:
                print(f"[Restart] Warning: Error stopping goal_view publisher: {e}")
        
        # ========== 步骤3: 停止并重启 ROS 订阅器 ==========
        print("\n[Restart] Step 3: Restarting ROS data ingestion...")
        if self.ros_data_ingestion:
            try:
                # 停止旧订阅器
                self.ros_data_ingestion.stop()
                print("[Restart] ✓ ROS subscriptions stopped")
                
                # 等待一小段时间确保订阅器完全关闭
                time.sleep(0.5)
                
                # 重新创建 ROSDataIngestion 实例
                self.ros_data_ingestion = ROSDataIngestion(self.config, self.buffer)
                print("[Restart] ✓ ROS data ingestion recreated")
            except Exception as e:
                print(f"[Restart] Warning: Error restarting ROS ingestion: {e}")
        
        # ========== 步骤4: 清空结果变量 ==========
        print("\n[Restart] Step 4: Clearing result variables...")
        
        # 清空首个有效目标信息
        self.first_valid_goal = None
        self.first_valid_frame_data = None
        
        # 清空最优位姿
        with self.best_goal_pose_lock:
            self.best_goal_pose = None
        
        # 重置检测状态
        with self.detection_status_lock:
            self.detection_status = False
        
        print("[Restart] ✓ Result variables cleared")
        
        # ========== 步骤5: 清空 TargetManager ==========
        print("\n[Restart] Step 5: Clearing TargetManager...")
        
        # 重新初始化 TargetManager
        self.target_manager = TargetManager(
            d_merge=self.config.get('d_merge', 1.0),
            n_valid=self.config.get('n_valid', 5),
            ema_alpha=self.config.get('ema_alpha', 0.3)
        )
        
        print("[Restart] ✓ TargetManager cleared")
        
        # ========== 步骤6: 清空队列 ==========
        print("\n[Restart] Step 6: Clearing queues...")
        self.buffer.clear_raw_queue()
        print("[Restart] ✓ Queues cleared")
        
        # ========== 步骤7: 重置线程完成标志 ==========
        print("\n[Restart] Step 7: Resetting thread flags...")
        self.ingestion_finished = False
        self.processing_finished = False
        print("[Restart] ✓ Thread flags reset")
        
        # ========== 步骤8: 清空传感器数据缓存 ==========
        print("\n[Restart] Step 8: Clearing sensor data cache...")
        if hasattr(self.ros_data_ingestion, 'clear_cache'):
            self.ros_data_ingestion.clear_cache()
            print("[Restart] ✓ Sensor data cache cleared")
        
        # ========== 步骤9: 清空GPU和CPU缓存（但不卸载模型）==========
        print("\n[Restart] Step 9: Clearing GPU and CPU cache (keeping models loaded)...")
        
        # 清空GPU缓存（不影响已加载的模型）
        if torch.cuda.is_available():
            torch.cuda.empty_cache()
            torch.cuda.synchronize()
            print("[Restart] ✓ GPU cache cleared (models retained)")
        
        # 清空语义检测器缓存（如果有）
        if hasattr(self.semantic_detector, 'clear_cache'):
            self.semantic_detector.clear_cache()
        
        # 清空几何处理器缓存（如果有）
        if hasattr(self.obj_center_selector, 'clear_cache'):
            self.obj_center_selector.clear_cache()
        
        print("[Restart] ✓ CPU cache cleared")
        
        # ========== 步骤10: 重置统计信息 ==========
        print("\n[Restart] Step 10: Resetting statistics...")
        with self.stats_lock:
            self.stats['processed_frames'] = 0
            self.stats['detections'] = 0
            self.stats['observations_generated'] = 0
            # 保留 ingested_frames（累计值）
        print("[Restart] ✓ Statistics reset")
        
        # ========== 步骤11: 退出结束待定状态 ==========
        with self.pending_finish_lock:
            self.pending_finish = False
        print("[Restart] ✓ Exited pending finish state")
        
        # ========== 步骤12: 清空旧线程列表（保留当前线程引用）==========
        print("\n[Restart] Step 12: Updating thread list...")
        # 获取当前线程
        current_thread = threading.current_thread()
        # 只保留当前线程（它会在返回后自然退出）
        self.threads = [t for t in self.threads if t is current_thread]
        print(f"[Restart] ✓ Thread list updated (kept current thread: {current_thread.name})")
        
        # ========== 步骤12: 重新启动数据输入线程 ==========
        print("\n[Restart] Step 12: Restarting data ingestion thread...")
        self.running = True  # 重新启用运行标志
        
        # 创建新的数据输入线程
        ingestion_thread = threading.Thread(target=self.data_ingestion_thread, name="DataIngestion-Restarted")
        ingestion_thread.start()
        self.threads.append(ingestion_thread)
        
        print("[Restart] ✓ Data ingestion thread restarted")
        
        # ========== 步骤13: 重新启动处理线程 ==========
        print("\n[Restart] Step 13: Restarting processing thread...")
        
        # 创建新的处理线程
        processing_thread = threading.Thread(target=self.processing_thread, name="Processing-Restarted")
        processing_thread.start()
        self.threads.append(processing_thread)
        
        print("[Restart] ✓ Processing thread restarted")
        
        print("\n" + "=" * 80)
        print("✓ Detection restart completed!")
        print("=" * 80 + "\n")

    def _start_goal_view_publisher(self):
        """
        启动 goal_view 定时发布器
        
        在结束流程后持续发布最优观测位姿，供其他节点读取
        """
        # 计算并存储最优观测位姿
        valid_instance = self.target_manager.get_first_valid_instance()
        
        if valid_instance is None:
            print("[Publisher] Warning: No VALID instance, cannot start goal_view publisher")
            return
        
        best_pose = valid_instance.compute_best_observation_pose()
        
        if best_pose is None:
            print("[Publisher] Warning: Cannot compute best pose, cannot start goal_view publisher")
            return
        
        # 存储最优位姿
        with self.best_goal_pose_lock:
            self.best_goal_pose = best_pose
        
        # 启动定时发布器
        if self.goal_view_timer is None:
            self.goal_view_timer = rospy.Timer(
                rospy.Duration(1.0 / self.goal_view_publish_rate),
                self._publish_goal_view_callback
            )
            print(f"[Publisher] ✓ goal_view publisher started (rate: {self.goal_view_publish_rate} Hz)")
        else:
            print("[Publisher] goal_view publisher already running")

    def _publish_goal_view_callback(self, event):
        """
        定时发布 goal_view 回调函数
        
        持续发布最优观测位姿到 /goal_view 话题
        """
        with self.best_goal_pose_lock:
            best_pose = self.best_goal_pose
        
        if best_pose is None:
            return
        
        # 构建 PoseStamped 消息
        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "map"
        
        # 位置
        pose_msg.pose.position.x = best_pose['position'][0]
        pose_msg.pose.position.y = best_pose['position'][1]
        pose_msg.pose.position.z = best_pose['position'][2]
        
        # 姿态（四元数）
        pose_msg.pose.orientation.x = best_pose['quaternion'][0]
        pose_msg.pose.orientation.y = best_pose['quaternion'][1]
        pose_msg.pose.orientation.z = best_pose['quaternion'][2]
        pose_msg.pose.orientation.w = best_pose['quaternion'][3]
        
        # 发布
        self.goal_view_pub.publish(pose_msg)

    def stop(self):
        """停止所有线程和定时器"""
        print("\nStopping ObjDetNode...")
        self.running = False

        # 停止所有定时器
        if self._rviz_timer is not None:
            try:
                self._rviz_timer.shutdown()
            except Exception:
                pass
            self._rviz_timer = None
        
        if self._status_timer is not None:
            try:
                self._status_timer.shutdown()
            except Exception:
                pass
            self._status_timer = None
        
        if self._fact_table_timer is not None:
            try:
                self._fact_table_timer.shutdown()
            except Exception:
                pass
            self._fact_table_timer = None
        
        # 停止 goal_view 定时器
        if self.goal_view_timer is not None:
            try:
                self.goal_view_timer.shutdown()
                print("[Stop] goal_view publisher stopped")
            except Exception:
                pass
            self.goal_view_timer = None
        
        # 等待所有线程结束
        for thread in self.threads:
            if thread.is_alive():
                thread.join(timeout=5.0)

    def save_results(self):
        """
        保存所有结果（统一的结束流程）
        
        根据 target_mode 保存不同的输出：
        - 所有模式：检测图像、cache_table.txt
        - target_mode != 1/2：fact_table.txt（按 seen_count 排序）
        - target_mode == 1/2：goal_view.txt（最优观测位姿）
        """
        print("\n" + "=" * 80)
        print("Entering Finish Procedure...")
        print("=" * 80)
        
        with self.target_mode_lock:
            mode = self.target_mode
        
        # a. 语义检测图像已在处理过程中保存到 detection_output_dir
        print(f"\n[Save] Detection images saved to: {self.detection_output_dir}")
        
        # b. 保存 Cache_Table
        cache_table_path = os.path.join(self.output_dir, 'cache_table.txt')
        self.target_manager.save_cache_table(cache_table_path)
        
        # c. 根据模式保存不同的输出
        if mode == 1 or mode == 2:
            # 搜索/确认模式：保存 goal_view.txt
            print(f"\n[Save] Mode = {mode} (Search/Confirm), saving goal_view.txt...")
            self._save_goal_view()
            
            # 发布 goal_view 到 ROS 话题
            self._publish_goal_view()
        else:
            # 统计模式或其他模式：同时保存 fact_table.txt 和 goal_view.txt
            print(f"\n[Save] Mode = {mode} (Statistics/Other), saving fact_table.txt and goal_view.txt...")
            fact_table_path = os.path.join(self.output_dir, 'fact_table.txt')
            self.target_manager.save_fact_table(fact_table_path)
            
            # 如果启用了 stop_on_first_valid，也保存 goal_view
            if self.stop_on_first_valid and self.first_valid_goal is not None:
                print(f"\n[Save] stop_on_first_valid=True, also saving goal_view.txt...")
                self._save_goal_view()
                # 注意：不在这里调用 _publish_goal_view()
                # 因为会在 finish_procedure 中启动定时发布器持续发布
        
        print("\n" + "=" * 80)
        print("All results saved!")
        print("=" * 80)

    def _save_goal_view(self):
        """
        保存最优观测位姿到 goal_view.txt
        
        使用第一个 VALID 实例的最佳观测位姿
        """
        # 获取第一个 VALID 实例
        valid_instance = self.target_manager.get_first_valid_instance()
        
        if valid_instance is None:
            print("[Save] Warning: No VALID instance found, cannot save goal_view.txt")
            return
        
        # 计算最佳观测位姿
        best_pose = valid_instance.compute_best_observation_pose()
        
        if best_pose is None:
            print("[Save] Warning: Cannot compute best observation pose (insufficient history)")
            return
        
        # 保存到文件
        goal_view_path = os.path.join(self.output_dir, 'goal_view.txt')
        with open(goal_view_path, 'w') as f:
            f.write("# Goal View - Best Observation Pose\n")
            f.write("# Generated for first VALID instance\n")
            f.write("=" * 80 + "\n\n")
            
            f.write("Target Instance:\n")
            f.write(f"  Instance ID: {valid_instance.instance_id}\n")
            f.write(f"  Position (X, Y, Z): ({valid_instance.x:.6f}, {valid_instance.y:.6f}, {valid_instance.z:.6f})\n")
            f.write(f"  Confidence: {valid_instance.confidence:.6f}\n")
            f.write(f"  Seen Count: {valid_instance.seen_count}\n")
            f.write(f"  State: {valid_instance.state.name}\n\n")
            
            f.write("Best Observation Pose:\n")
            f.write(f"  Position (X, Y, Z): ({best_pose['position'][0]:.6f}, "
                   f"{best_pose['position'][1]:.6f}, {best_pose['position'][2]:.6f})\n")
            f.write(f"  Orientation (Roll, Pitch, Yaw) [rad]: ({best_pose['orientation'][0]:.6f}, "
                   f"{best_pose['orientation'][1]:.6f}, {best_pose['orientation'][2]:.6f})\n")
            f.write(f"  Orientation (Roll, Pitch, Yaw) [deg]: ({np.rad2deg(best_pose['orientation'][0]):.2f}, "
                   f"{np.rad2deg(best_pose['orientation'][1]):.2f}, {np.rad2deg(best_pose['orientation'][2]):.2f})\n")
            f.write(f"  Quaternion (x, y, z, w): ({best_pose['quaternion'][0]:.6f}, "
                   f"{best_pose['quaternion'][1]:.6f}, {best_pose['quaternion'][2]:.6f}, "
                   f"{best_pose['quaternion'][3]:.6f})\n")
            f.write(f"  Observation Confidence: {best_pose['confidence']:.6f}\n")
            f.write(f"  Observation Timestamp: {best_pose['timestamp']}\n")
            f.write(f"  Target Position: ({best_pose['target_position'][0]:.6f}, "
                   f"{best_pose['target_position'][1]:.6f}, {best_pose['target_position'][2]:.6f})\n\n")
            
            # 计算距离
            distance = np.linalg.norm(
                np.array(best_pose['position']) - np.array(best_pose['target_position'])
            )
            f.write(f"  Distance to Target: {distance:.3f} m\n")
        
        print(f"[Save] ✓ goal_view.txt saved to: {goal_view_path}")
        
        # 打印到终端
        print(f"\n{'='*80}")
        print("🎯 Goal View - Best Observation Pose:")
        print(f"{'='*80}")
        print(f"  Target Instance ID: {valid_instance.instance_id}")
        print(f"  Target Position: ({valid_instance.x:.3f}, {valid_instance.y:.3f}, {valid_instance.z:.3f})")
        print(f"  Target Confidence: {valid_instance.confidence:.3f}")
        print(f"  Target Seen Count: {valid_instance.seen_count}")
        print(f"\n  Camera Position: ({best_pose['position'][0]:.3f}, "
              f"{best_pose['position'][1]:.3f}, {best_pose['position'][2]:.3f})")
        print(f"  Camera Yaw: {np.rad2deg(best_pose['orientation'][2]):.2f}° (pointing to target)")
        print(f"  Distance to Target: {distance:.3f} m")
        print(f"  Observation Confidence: {best_pose['confidence']:.3f}")
        print(f"{'='*80}\n")

    def _publish_goal_view(self):
        """
        发布最优观测位姿到 /goal_view 话题（一次性发布，用于 mode=1/2）
        
        注意：这个方法只在 mode=1/2 时调用一次
        对于 stop_on_first_valid 模式，使用定时发布器持续发布
        """
        # 获取第一个 VALID 实例
        valid_instance = self.target_manager.get_first_valid_instance()
        
        if valid_instance is None:
            return
        
        # 计算最佳观测位姿
        best_pose = valid_instance.compute_best_observation_pose()
        
        if best_pose is None:
            return
        
        # 构建 PoseStamped 消息
        pose_msg = PoseStamped()
        pose_msg.header.stamp = rospy.Time.now()
        pose_msg.header.frame_id = "map"
        
        # 位置
        pose_msg.pose.position.x = best_pose['position'][0]
        pose_msg.pose.position.y = best_pose['position'][1]
        pose_msg.pose.position.z = best_pose['position'][2]
        
        # 姿态（四元数）
        pose_msg.pose.orientation.x = best_pose['quaternion'][0]
        pose_msg.pose.orientation.y = best_pose['quaternion'][1]
        pose_msg.pose.orientation.z = best_pose['quaternion'][2]
        pose_msg.pose.orientation.w = best_pose['quaternion'][3]
        
        # 发布
        self.goal_view_pub.publish(pose_msg)
        print(f"[Publish] goal_view published to /goal_view topic (one-time)")


    def print_final_statistics(self):
        """打印最终统计信息"""
        print("\n" + "=" * 80)
        print("Final Statistics")
        print("=" * 80)
        
        with self.target_mode_lock:
            mode = self.target_mode
        
        print(f"\nMode: {mode}")
        if mode == 1:
            print("  (Search Mode)")
        elif mode == 2:
            print("  (Confirm Mode)")
        elif mode == -1:
            print("  (Multi-Object Statistics Mode)")
        else:
            print("  (Statistics Mode)")
        
        print(f"\nProcessing Statistics:")
        print(f"  Ingested frames: {self.stats['ingested_frames']}")
        print(f"  Processed frames: {self.stats['processed_frames']}")
        print(f"  Detections: {self.stats['detections']}")
        print(f"  Observations generated: {self.stats['observations_generated']}")
        
        if self.stats['processed_frames'] > 0:
            detection_rate = 100.0 * self.stats['detections'] / self.stats['processed_frames']
            print(f"  Detection rate: {detection_rate:.1f}%")
        
        print(f"\nBuffer Statistics:")
        self.buffer.print_statistics()
        
        print(f"\nTarget Manager Statistics:")
        self.target_manager.print_summary()
        
        # 根据模式显示不同的输出信息
        if mode == 1 or mode == 2:
            # 搜索/确认模式：显示 goal_view 信息
            valid_instance = self.target_manager.get_first_valid_instance()
            if valid_instance is not None:
                print(f"\n{'='*80}")
                print("Goal View Summary:")
                print(f"{'='*80}")
                print(f"  First VALID Instance: {valid_instance.instance_id}")
                print(f"  Position: ({valid_instance.x:.3f}, {valid_instance.y:.3f}, {valid_instance.z:.3f})")
                print(f"  Confidence: {valid_instance.confidence:.3f}")
                print(f"  Seen Count: {valid_instance.seen_count}")
                print(f"  Output: goal_view.txt")
                print(f"{'='*80}")
        else:
            # 统计模式：显示 fact_table 信息
            stats = self.target_manager.get_statistics()
            print(f"\n{'='*80}")
            print("Fact Table Summary:")
            print(f"{'='*80}")
            print(f"  Total Instances: {stats['total_instances']}")
            print(f"  VALID Instances: {stats['valid_instances']}")
            print(f"  Output: fact_table.txt (sorted by seen_count)")
            print(f"{'='*80}")
        
        print("=" * 80)


def main():
    """主函数"""
    rospy.init_node('obj_det_node', anonymous=False)

    config = {
        # ROS Topics
        'rgb_topic': rospy.get_param('~topics/rgb_image', '/camera/color/image_raw'),
        'depth_topic': rospy.get_param('~topics/depth_image', '/camera/depth/image_raw'),
        'pose_topic': rospy.get_param('~topics/pose', '/mavros/local_position/pose'),
        'camera_info_topic': rospy.get_param('~topics/camera_info', '/camera/color/camera_info'),

        # Frame synchronization
        'sync_queue_size': rospy.get_param('~sync/queue_size', 10),
        'sync_slop': rospy.get_param('~sync/slop', 0.1),

        # Processing
        'box_threshold': rospy.get_param('~processing/box_threshold', 0.35),
        'text_threshold': rospy.get_param('~processing/text_threshold', 0.30),
        'keyframe_buffer_size': rospy.get_param('~processing/keyframe_buffer_size', 2),
        'sam_downscale_ratio': rospy.get_param('~processing/sam_downscale_ratio', 1.0),
        
        # Early stopping
        'stop_on_first_valid': rospy.get_param('~processing/stop_on_first_valid', False),
        'min_valid_confidence': rospy.get_param('~processing/min_valid_confidence', 0.0),

        # Buffer
        'raw_queue_maxlen': rospy.get_param('~buffer/raw_queue_maxlen', 100),
        'semantic_queue_maxlen': rospy.get_param('~buffer/semantic_queue_maxlen', 50),
        'drop_oldest': rospy.get_param('~buffer/drop_oldest', True),

        # Target manager
        'd_merge': rospy.get_param('~target_manager/d_merge', 1.0),
        'n_valid': rospy.get_param('~target_manager/n_valid', 5),
        'ema_alpha': rospy.get_param('~target_manager/ema_alpha', 0.3),

        # Output
        'output_dir': rospy.get_param('~output/output_dir', './output'),

        # RViz visualization
        'rviz_enabled': rospy.get_param('~rviz/enabled', True),
        'rviz_frame_id': rospy.get_param('~rviz/frame_id', 'map'),
        'rviz_publish_rate': rospy.get_param('~rviz/rate', 2.0),
        'rviz_sphere_scale': rospy.get_param('~rviz/sphere_scale', 0.15),
        'rviz_cache_max_points': rospy.get_param('~rviz/cache_max_points', 200),

        # Shutdown behavior
        'auto_shutdown_when_idle': rospy.get_param('~shutdown/auto_when_idle', False),

        # Models
        'groundingdino_config': rospy.get_param(
            '~models/groundingdino_config',
            '/home/muye/catkin_ws/GSA_goal/GroundingDINO/groundingdino/config/GroundingDINO_SwinT_OGC.py',
        ),
        'groundingdino_checkpoint': rospy.get_param(
            '~models/groundingdino_checkpoint',
            '/home/muye/catkin_ws/GSA_goal/models/groundingdino_swint_ogc.pth',
        ),
        'sam_checkpoint': rospy.get_param(
            '~models/sam_checkpoint',
            '/home/muye/catkin_ws/GSA_goal/models/sam_vit_b_01ec64.pth',
        ),
        'sam_model_type': rospy.get_param('~models/sam_model_type', 'vit_b'),

        # Semantic-related params (used by objCenterSelector)
        'seman': rospy.get_param('~seman', {}),
    }

    
    # 创建节点
    node = ObjDetNode(config)

    def _shutdown_hook():
        if node.running:
            print("\n[Shutdown] ROS is shutting down, stopping ObjDetNode...")
            node.stop()

    rospy.on_shutdown(_shutdown_hook)
    
    try:
        # 启动节点
        node.start()

        rospy.spin()
        
    except KeyboardInterrupt:
        print("\n\nKeyboard interrupt received, stopping...")
        node.stop()
    except Exception as e:
        print(f"\n\nError occurred: {e}")
        import traceback
        traceback.print_exc()
        node.stop()
    finally:
        # 只有在没有执行过 finish_procedure 的情况下才保存结果
        # finish_procedure 会在检测成功时自动调用 save_results 和 print_final_statistics
        if not node.stop_on_first_valid or node.first_valid_goal is None:
            # 保存结果
            node.save_results()
            
            # 打印统计信息
            node.print_final_statistics()
        
        print("\n" + "=" * 80)
        print("ObjDetNode finished!")
        print("=" * 80)


if __name__ == '__main__':
    main()
