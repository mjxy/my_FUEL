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
        
        # Round timer (gated by /target_mode)
        self._round_timer_lock = threading.Lock()
        self._round_timer_running = False
        self._round_timer_last_start = None
        self._round_timer_accum = 0.0

        # Result CSV
        self._result_csv_lock = threading.Lock()
        self.result_dir = '/home/muye/catkin_ws/FUEL9/src/data/result'
        self.result_csv_path = os.path.join(self.result_dir, 'result.csv')
        os.makedirs(self.result_dir, exist_ok=True)
        self._result_seq = self._load_result_seq()
        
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

        # ===== 模型选择（默认 YOLO-World，DINO 可选） =====
        default_detector_type = config.get('detector_type', 'yolo_world')
        self.detector_type = rospy.get_param('~models/detector_type', rospy.get_param('~detector_type', default_detector_type))
        self.detector_type = str(self.detector_type or '').strip().lower() or 'yolo_world'

        self.yolo_checkpoint_path = rospy.get_param(
            '~models/yolo_checkpoint',
            rospy.get_param('~yolo_checkpoint', config.get('yolo_checkpoint', '')),
        )
        self.yolo_iou = float(
            rospy.get_param('~models/yolo_iou', rospy.get_param('~yolo_iou', config.get('yolo_iou', 0.7)))
        )

        self.dino_config_path = None
        self.dino_checkpoint_path = None

        if self.detector_type in {'grounding_dino', 'dino'}:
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
        else:
            print(
                "[ObjDetNode] Using YOLO-World paths:\n"
                f"  checkpoint: {self.yolo_checkpoint_path}\n"
                f"  iou: {self.yolo_iou}"
            )

        # 初始化语义检测器（接口保持不变：detect() -> {bbox, confidence, observations}）
        print("\n[Init] Loading SemanticDetector model...")
        self.semantic_detector = SemanticDetector(
            detector_type=self.detector_type,
            yolo_checkpoint=self.yolo_checkpoint_path,
            yolo_iou=self.yolo_iou,
            config_path=self.dino_config_path or config.get('groundingdino_config'),
            checkpoint_path=self.dino_checkpoint_path or config.get('groundingdino_checkpoint'),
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
        print(f"  Output: cache_table + fact_table")
        print(f"  RGB topic: {config.get('rgb_topic', 'N/A')}")
        print(f"  Depth topic: {config.get('depth_topic', 'N/A')}")
        print(f"  Pose topic: {config.get('pose_topic', 'N/A')}")
        print(f"  Target mode topic: /target_mode")
        print(f"  Detection status topic: /detection_status (published at {self.status_publish_rate} Hz)")
        print(f"  Fact table topic: /fact_table (published at {self.fact_table_publish_rate} Hz, mode != 1/2)")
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
        当接收到 target_mode == 0 时，暂停工作模式并停止计时
        """
        with self.target_mode_lock:
            self.target_mode = msg.data

            if self.target_mode != 0:
                if not self.work_enabled:
                    self.work_enabled = True
                    self._reset_round_timer()
                    print(f"\n{'='*80}")
                    print(f"[Target Mode] Received target_mode = {self.target_mode}")
                    print(f"[Target Mode] ✓ Work mode ENABLED! Starting detection...")
                    print(f"{'='*80}\n")
                self._resume_round_timer()
            else:
                print(f"\n{'='*80}")
                print(f"[Target Mode] Received target_mode = 0")
                print(f"[Target Mode] ⏸ Work mode DISABLED (paused). Waiting for /target_mode != 0 to resume")
                print(f"{'='*80}\n")
                self.work_enabled = False
                self._pause_round_timer()

    def _resume_round_timer(self):
        with self._round_timer_lock:
            if self._round_timer_running:
                return
            self._round_timer_running = True
            self._round_timer_last_start = time.time()

    def _pause_round_timer(self):
        with self._round_timer_lock:
            if not self._round_timer_running:
                return
            now = time.time()
            if self._round_timer_last_start is not None:
                self._round_timer_accum += max(0.0, now - self._round_timer_last_start)
            self._round_timer_running = False
            self._round_timer_last_start = None

    def _reset_round_timer(self):
        with self._round_timer_lock:
            self._round_timer_running = False
            self._round_timer_last_start = None
            self._round_timer_accum = 0.0

    def _finish_round_timer(self) -> float:
        with self._round_timer_lock:
            if self._round_timer_running and self._round_timer_last_start is not None:
                now = time.time()
                self._round_timer_accum += max(0.0, now - self._round_timer_last_start)
            self._round_timer_running = False
            self._round_timer_last_start = None
            return float(self._round_timer_accum)

    def _load_result_seq(self) -> int:
        import csv

        if not os.path.exists(self.result_csv_path):
            return 0

        try:
            with open(self.result_csv_path, 'r') as f:
                rows = list(csv.reader(f))
            if not rows:
                return 0
            for row in reversed(rows):
                if not row:
                    continue
                if row[0].strip().isdigit():
                    return int(row[0].strip())
            return 0
        except Exception:
            return 0

    def _append_result_csv(self, target_label: str, center_xyz, elapsed_s: float):
        import csv

        with self._result_csv_lock:
            file_exists = os.path.exists(self.result_csv_path)
            with open(self.result_csv_path, 'a', newline='') as f:
                writer = csv.writer(f)
                if not file_exists:
                    writer.writerow(['seq', 'target_label', 'center_x', 'center_y', 'center_z', 'elapsed_s'])
                self._result_seq += 1
                writer.writerow([
                    self._result_seq,
                    target_label,
                    float(center_xyz[0]),
                    float(center_xyz[1]),
                    float(center_xyz[2]),
                    float(elapsed_s),
                ])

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
    
    def _request_decision_from_dataset(self, target_center_xyz):
        """
        调用 dataset_ros_publisher_node 的服务请求决策
        
        Args:
            target_center_xyz: 目标质心坐标 (x,y,z)，如果为 None 表示检测失败
            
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
        
        if target_center_xyz is not None:
            target_msg.pose.position.x = float(target_center_xyz[0])
            target_msg.pose.position.y = float(target_center_xyz[1])
            target_msg.pose.position.z = float(target_center_xyz[2])
            target_msg.pose.orientation.w = 1.0
        
        try:
            # 等待服务可用（最多5秒）
            print("[Service] Waiting for '/uav/request_decision' service...")
            rospy.wait_for_service('/uav/request_decision', timeout=5.0)
            
            # 调用服务
            print("[Service] Calling '/uav/request_decision' service...")
            if target_center_xyz is not None:
                print(f"[Service] Sending target position: ({target_center_xyz[0]:.3f}, "
                      f"{target_center_xyz[1]:.3f}, {target_center_xyz[2]:.3f})")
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
        4. 请求 UAV 端决策服务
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
        
        # ========== 步骤6: 保存 CSV 并请求 UAV 端决策 ==========
        print("\n[Finish] Step 6: Requesting decision from UAV...")

        elapsed_s = self._finish_round_timer()

        valid_instance = self.target_manager.get_first_valid_instance()
        center_xyz = None
        if valid_instance is not None:
            center_xyz = (valid_instance.x, valid_instance.y, valid_instance.z)
        else:
            center_xyz = (0.0, 0.0, 0.0)

        self._append_result_csv(self.target_label, center_xyz, elapsed_s)

        decision = self._request_decision_from_dataset(center_xyz)

        if decision == 1:  # RESTART
            print("[Finish] Decision: RESTART - Restarting detection...")
            self._restart_detection()
            return

        print("[Finish] Decision: SHUTDOWN - Shutting down node...")
        self.running = False
        try:
            rospy.signal_shutdown("Detection completed, UAV requested shutdown")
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

        # Pause processing until /target_mode becomes nonzero again
        with self.target_mode_lock:
            self.target_mode = 0
            self.work_enabled = False

        print(f"\n{'='*80}")
        print("[Restart] ⏸ Work mode DISABLED (target_mode forced to 0)")
        print("[Restart] Waiting for dataset node to publish /target_mode != 0 before restarting processing")
        print(f"{'='*80}\n")
        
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
        
        # ========== 步骤1: 停止并重启 ROS 订阅器 ==========
        print("\n[Restart] Step 1: Restarting ROS data ingestion...")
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
        
        # ========== 步骤2: 清空结果变量 ==========
        print("\n[Restart] Step 2: Clearing result variables...")
        
        # 清空首个有效目标信息
        self.first_valid_goal = None
        self.first_valid_frame_data = None
        
        self._reset_round_timer()
        
        # 重置检测状态
        with self.detection_status_lock:
            self.detection_status = False
        
        print("[Restart] ✓ Result variables cleared")
        
        # ========== 步骤3: 清空 TargetManager ==========
        print("\n[Restart] Step 3: Clearing TargetManager...")
        
        # 重新初始化 TargetManager
        self.target_manager = TargetManager(
            d_merge=self.config.get('d_merge', 1.0),
            n_valid=self.config.get('n_valid', 5),
            ema_alpha=self.config.get('ema_alpha', 0.3)
        )
        
        print("[Restart] ✓ TargetManager cleared")
        
        # ========== 步骤4: 清空队列 ==========
        print("\n[Restart] Step 4: Clearing queues...")
        self.buffer.clear_raw_queue()
        print("[Restart] ✓ Queues cleared")
        
        # ========== 步骤5: 重置线程完成标志 ==========
        print("\n[Restart] Step 5: Resetting thread flags...")
        self.ingestion_finished = False
        self.processing_finished = False
        print("[Restart] ✓ Thread flags reset")
        
        # ========== 步骤6: 清空传感器数据缓存 ==========
        print("\n[Restart] Step 6: Clearing sensor data cache...")
        if hasattr(self.ros_data_ingestion, 'clear_cache'):
            self.ros_data_ingestion.clear_cache()
            print("[Restart] ✓ Sensor data cache cleared")
        
        # ========== 步骤7: 清空GPU和CPU缓存（但不卸载模型）==========
        print("\n[Restart] Step 7: Clearing GPU and CPU cache (keeping models loaded)...")
        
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
        
        # ========== 步骤8: 重置统计信息 ==========
        print("\n[Restart] Step 8: Resetting statistics...")
        with self.stats_lock:
            self.stats['processed_frames'] = 0
            self.stats['detections'] = 0
            self.stats['observations_generated'] = 0
            # 保留 ingested_frames（累计值）
        print("[Restart] ✓ Statistics reset")
        
        # ========== 步骤9: 退出结束待定状态 ==========
        with self.pending_finish_lock:
            self.pending_finish = False
        print("[Restart] ✓ Exited pending finish state")
        
        # ========== 步骤10: 清空旧线程列表（保留当前线程引用）==========
        print("\n[Restart] Step 10: Updating thread list...")
        # 获取当前线程
        current_thread = threading.current_thread()
        # 只保留当前线程（它会在返回后自然退出）
        self.threads = [t for t in self.threads if t is current_thread]
        print(f"[Restart] ✓ Thread list updated (kept current thread: {current_thread.name})")
        
        # ========== 步骤11: 重新启动数据输入线程 ==========
        print("\n[Restart] Step 11: Restarting data ingestion thread...")
        self.running = True  # 重新启用运行标志
        
        # 创建新的数据输入线程
        ingestion_thread = threading.Thread(target=self.data_ingestion_thread, name="DataIngestion-Restarted")
        ingestion_thread.start()
        self.threads.append(ingestion_thread)
        
        print("[Restart] ✓ Data ingestion thread restarted")
        
        # ========== 步骤12: 重新启动处理线程 ==========
        print("\n[Restart] Step 12: Restarting processing thread...")
        
        # 创建新的处理线程
        processing_thread = threading.Thread(target=self.processing_thread, name="Processing-Restarted")
        processing_thread.start()
        self.threads.append(processing_thread)
        
        print("[Restart] ✓ Processing thread restarted")
        
        print("\n" + "=" * 80)
        print("✓ Detection restart completed!")
        print("=" * 80 + "\n")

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
        
        # 等待所有线程结束
        for thread in self.threads:
            if thread.is_alive():
                thread.join(timeout=5.0)

    def save_results(self):
        """
        保存所有结果（统一的结束流程）
        
        保存检测图像、cache_table.txt、fact_table.txt
        """
        print("\n" + "=" * 80)
        print("Entering Finish Procedure...")
        print("=" * 80)
        
        # a. 语义检测图像已在处理过程中保存到 detection_output_dir
        print(f"\n[Save] Detection images saved to: {self.detection_output_dir}")
        
        # b. 保存 Cache_Table
        cache_table_path = os.path.join(self.output_dir, 'cache_table.txt')
        self.target_manager.save_cache_table(cache_table_path)
        
        # c. 保存 Fact_Table
        fact_table_path = os.path.join(self.output_dir, 'fact_table.txt')
        self.target_manager.save_fact_table(fact_table_path)
        
        print("\n" + "=" * 80)
        print("All results saved!")
        print("=" * 80)

    def print_final_statistics(self):
        """打印最终统计信息"""
        print("\n" + "=" * 80)
        print("Final Statistics")
        print("=" * 80)
        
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
        'detector_type': rospy.get_param(
            '~models/detector_type',
            rospy.get_param('~detector_type', 'yolo_world'),
        ),
        'yolo_checkpoint': rospy.get_param(
            '~models/yolo_checkpoint',
            rospy.get_param('~yolo_checkpoint', '/media/muye/APP/Ubuntu/model/yolov8l-world.pt'),
        ),
        'yolo_iou': rospy.get_param(
            '~models/yolo_iou',
            rospy.get_param('~yolo_iou', 0.7),
        ),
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
