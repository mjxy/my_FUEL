import numpy as np
from enum import IntEnum
from typing import List, Dict, Optional, Tuple


class InstanceState(IntEnum):
    """目标实例状态枚举"""
    CANDIDATE = 0  # 观测不足，未确认
    VALID = 1      # 满足稳定性与观测阈值
    ASSIGNED = 2   # 已分配给UGV，正在前往
    COMPLETED = 3  # UGV已确认完成


class TempStamp:
    """
    临时观测帧结构体
    Cache_Table中的单个观测记录
    """
    def __init__(self, obs_id: int, instance_id: int, x: float, y: float, z: float, 
                 confidence: float, timestamp: int):
        self.obs_id = obs_id              # 观测ID（第几次观测）
        self.instance_id = instance_id    # 关联的实例ID
        self.x = x                        # 世界坐标系X
        self.y = y                        # 世界坐标系Y
        self.z = z                        # 世界坐标系Z
        self.confidence = confidence      # 置信度
        self.timestamp = timestamp        # 时间戳

    def to_dict(self) -> Dict:
        """转换为字典格式"""
        return {
            'obs_id': self.obs_id,
            'instance_id': self.instance_id,
            'x': self.x,
            'y': self.y,
            'z': self.z,
            'confidence': self.confidence,
            'timestamp': self.timestamp
        }

    def __repr__(self):
        return (f"TempStamp(obs_id={self.obs_id}, instance_id={self.instance_id}, "
                f"xyz=[{self.x:.2f}, {self.y:.2f}, {self.z:.2f}], "
                f"conf={self.confidence:.2f}, t={self.timestamp})")


class GoalInstance:
    """
    目标实例结构体
    Fact_Table中的单个目标物体实例
    """
    def __init__(self, instance_id: int, x: float, y: float, z: float, 
                 confidence: float, timestamp: int, camera_pose: np.ndarray = None):
        self.instance_id = instance_id    # 实例ID
        self.x = x                        # 世界坐标系X（EMA更新）
        self.y = y                        # 世界坐标系Y（EMA更新）
        self.z = z                        # 世界坐标系Z（EMA更新）
        self.confidence = confidence      # 置信度（EMA更新）
        self.seen_count = 1               # 被观测次数
        self.state = InstanceState.CANDIDATE  # 初始状态为候选
        self.first_timestamp = timestamp  # 首次观测时间戳
        self.last_timestamp = timestamp   # 最后观测时间戳
        
        # 历史观测记录（用于计算最佳观测位姿）
        self.observation_history = []     # List[Dict]: 每个观测的详细信息
        if camera_pose is not None:
            self._add_observation_record(confidence, timestamp, camera_pose)

    def get_center(self) -> np.ndarray:
        """获取中心坐标"""
        return np.array([self.x, self.y, self.z])

    def _add_observation_record(self, confidence: float, timestamp: int, camera_pose: np.ndarray):
        """添加观测记录到历史"""
        self.observation_history.append({
            'confidence': confidence,
            'timestamp': timestamp,
            'camera_pose': camera_pose.copy()  # 4x4 变换矩阵
        })
    
    def update(self, x: float, y: float, z: float, confidence: float, 
               timestamp: int, camera_pose: np.ndarray = None, alpha: float = 0.3):
        """
        使用EMA（指数移动平均）更新实例属性
        
        Args:
            x, y, z: 新观测的中心坐标
            confidence: 新观测的置信度
            timestamp: 新观测的时间戳
            camera_pose: 相机位姿（4x4变换矩阵）
            alpha: EMA平滑系数（0-1），越大越重视新观测
        """
        # EMA更新位置
        self.x = alpha * x + (1 - alpha) * self.x
        self.y = alpha * y + (1 - alpha) * self.y
        self.z = alpha * z + (1 - alpha) * self.z
        
        # EMA更新置信度
        self.confidence = alpha * confidence + (1 - alpha) * self.confidence
        
        # 递增观测次数
        self.seen_count += 1
        
        # 更新时间戳
        self.last_timestamp = timestamp
        
        # 添加观测记录
        if camera_pose is not None:
            self._add_observation_record(confidence, timestamp, camera_pose)

    def compute_best_observation_pose(self) -> Optional[Dict]:
        """
        计算最佳观测位姿
        
        策略：
        1. 从历史观测中选择置信度第二大的观测（避免极端情况）
        2. 提取该观测的相机位置
        3. 计算 yaw 角使其指向目标中心（look_at 变换）
        4. roll 和 pitch 设为 0（无人机水平飞行）
        
        Returns:
            Dict 包含:
                - position: [x, y, z] 最佳观测位置
                - orientation: [roll, pitch, yaw] 最佳观测姿态（弧度）
                - quaternion: [x, y, z, w] 四元数表示
                - confidence: 该观测的置信度
                - timestamp: 该观测的时间戳
            如果观测历史不足，返回 None
        """
        if len(self.observation_history) < 1:
            return None
        
        # 按置信度排序
        sorted_obs = sorted(self.observation_history, key=lambda x: x['confidence'], reverse=True)
        
        # 选择置信度第二大的（如果只有一个观测，就选第一个）
        if len(sorted_obs) >= 2:
            best_obs = sorted_obs[1]
        else:
            best_obs = sorted_obs[0]
        
        # 提取相机位置（从 4x4 变换矩阵）
        camera_pose = best_obs['camera_pose']
        camera_position = camera_pose[:3, 3]  # [x, y, z]
        
        # 计算指向目标的方向向量
        target_position = np.array([self.x, self.y, self.z])
        direction = target_position - camera_position
        direction_xy = direction[:2]  # 只考虑 xy 平面
        
        # 计算 yaw 角（使用 atan2）
        yaw = np.arctan2(direction_xy[1], direction_xy[0])
        
        # roll 和 pitch 设为 0（无人机水平飞行）
        roll = 0.0
        pitch = 0.0
        
        # 计算四元数（从欧拉角 roll, pitch, yaw）
        # 使用 ZYX 顺序（yaw-pitch-roll）
        cy = np.cos(yaw * 0.5)
        sy = np.sin(yaw * 0.5)
        cp = np.cos(pitch * 0.5)
        sp = np.sin(pitch * 0.5)
        cr = np.cos(roll * 0.5)
        sr = np.sin(roll * 0.5)
        
        qw = cr * cp * cy + sr * sp * sy
        qx = sr * cp * cy - cr * sp * sy
        qy = cr * sp * cy + sr * cp * sy
        qz = cr * cp * sy - sr * sp * cy
        
        return {
            'position': camera_position.tolist(),
            'orientation': [roll, pitch, yaw],
            'quaternion': [qx, qy, qz, qw],
            'confidence': best_obs['confidence'],
            'timestamp': best_obs['timestamp'],
            'target_position': target_position.tolist()
        }
    
    def to_dict(self) -> Dict:
        """转换为字典格式"""
        return {
            'instance_id': self.instance_id,
            'x': self.x,
            'y': self.y,
            'z': self.z,
            'confidence': self.confidence,
            'seen_count': self.seen_count,
            'state': int(self.state),
            'state_name': self.state.name,
            'first_timestamp': self.first_timestamp,
            'last_timestamp': self.last_timestamp,
            'observation_count': len(self.observation_history)
        }

    def __repr__(self):
        return (f"GoalInstance(id={self.instance_id}, "
                f"xyz=[{self.x:.2f}, {self.y:.2f}, {self.z:.2f}], "
                f"conf={self.confidence:.2f}, seen={self.seen_count}, "
                f"state={self.state.name})")


class TargetManager:
    """
    目标物体查询管理类
    
    功能：
    1. 维护观测历史缓冲区（Cache_Table）
    2. 维护目标物体查询库（Fact_Table）
    3. 实现实例关联策略（基于距离阈值）
    4. 实现状态管理（CANDIDATE → VALID → ASSIGNED → COMPLETED）
    """

    def __init__(self, d_merge: float = 1.0, n_valid: int = 5, ema_alpha: float = 0.3):
        """
        初始化目标管理器

        Args:
            d_merge: 实例合并距离阈值（米），默认1.0m
            n_valid: 状态从CANDIDATE升级到VALID所需的最小观测次数，默认5
            ema_alpha: EMA平滑系数（0-1），越大越重视新观测，默认0.3
        """
        self.d_merge = d_merge
        self.n_valid = n_valid
        self.ema_alpha = ema_alpha

        # Cache_Table: 观测历史缓冲区
        self.cache_table: List[TempStamp] = []
        self.obs_counter = 0  # 观测计数器

        # Fact_Table: 目标物体查询库
        self.fact_table: List[GoalInstance] = []
        self.instance_counter = 0  # 实例计数器

        print(f"TargetManager initialized:")
        print(f"  Merge distance threshold: {d_merge} m")
        print(f"  Valid observation threshold: {n_valid}")
        print(f"  EMA alpha: {ema_alpha}")

    def add_observation(self, center_xyz: np.ndarray, confidence: float, 
                       timestamp: int, camera_pose: np.ndarray = None, debug: bool = False) -> int:
        """
        添加新的观测结果，执行实例关联并更新Fact_Table

        Args:
            center_xyz: 目标中心世界坐标 (3,)
            confidence: 检测置信度
            timestamp: 时间戳
            camera_pose: 相机位姿（4x4变换矩阵），用于计算最佳观测位姿
            debug: 是否输出调试信息

        Returns:
            instance_id: 关联的实例ID（新建或已存在）
        """
        x, y, z = center_xyz

        # 1. 实例关联：查找最近的可关联实例
        matched_instance, min_distance = self._find_nearest_instance(center_xyz)

        if matched_instance is not None:
            # 关联到已存在实例
            instance_id = matched_instance.instance_id
            matched_instance.update(x, y, z, confidence, timestamp, camera_pose, self.ema_alpha)
            
            if debug:
                print(f"[TargetManager] Observation associated with existing instance {instance_id}")
                print(f"  Distance: {min_distance:.3f} m")
                print(f"  Updated: {matched_instance}")
        else:
            # 创建新实例
            self.instance_counter += 1
            instance_id = self.instance_counter
            new_instance = GoalInstance(instance_id, x, y, z, confidence, timestamp, camera_pose)
            self.fact_table.append(new_instance)
            
            if debug:
                print(f"[TargetManager] New instance created: {instance_id}")
                print(f"  {new_instance}")

        # 2. 添加到Cache_Table
        self.obs_counter += 1
        temp_stamp = TempStamp(self.obs_counter, instance_id, x, y, z, confidence, timestamp)
        self.cache_table.append(temp_stamp)

        # 3. 更新实例状态
        self._update_instance_states(debug=debug)

        return instance_id

    def _find_nearest_instance(self, center_xyz: np.ndarray) -> Tuple[Optional[GoalInstance], float]:
        """
        查找最近的可关联实例（距离 < d_merge 且状态 ≠ COMPLETED）

        Args:
            center_xyz: 目标中心坐标 (3,)

        Returns:
            (matched_instance, distance): 匹配的实例和距离，如果没有匹配则返回(None, inf)
        """
        min_distance = float('inf')
        matched_instance = None

        for instance in self.fact_table:
            # 跳过已完成的实例
            if instance.state == InstanceState.COMPLETED:
                continue

            # 计算距离
            distance = np.linalg.norm(center_xyz - instance.get_center())

            # 检查是否满足合并条件
            if distance < self.d_merge and distance < min_distance:
                min_distance = distance
                matched_instance = instance

        return matched_instance, min_distance

    def _update_instance_states(self, debug: bool = False):
        """
        更新所有实例的状态（CANDIDATE → VALID）
        
        状态转换规则：
        - CANDIDATE → VALID: seen_count >= n_valid
        """
        for instance in self.fact_table:
            old_state = instance.state

            # CANDIDATE → VALID
            if instance.state == InstanceState.CANDIDATE and instance.seen_count >= self.n_valid:
                instance.state = InstanceState.VALID
                if debug:
                    print(f"[TargetManager] Instance {instance.instance_id} promoted: "
                          f"CANDIDATE → VALID (seen_count={instance.seen_count})")

    def assign_instance(self, instance_id: int) -> bool:
        """
        将实例标记为已分配（VALID → ASSIGNED）

        Args:
            instance_id: 实例ID

        Returns:
            bool: 是否成功分配
        """
        instance = self.get_instance(instance_id)
        if instance is None:
            print(f"Warning: Instance {instance_id} not found")
            return False

        if instance.state != InstanceState.VALID:
            print(f"Warning: Instance {instance_id} is not in VALID state (current: {instance.state.name})")
            return False

        instance.state = InstanceState.ASSIGNED
        print(f"[TargetManager] Instance {instance_id} assigned to UGV")
        return True

    def complete_instance(self, instance_id: int) -> bool:
        """
        将实例标记为已完成（ASSIGNED → COMPLETED）

        Args:
            instance_id: 实例ID

        Returns:
            bool: 是否成功完成
        """
        instance = self.get_instance(instance_id)
        if instance is None:
            print(f"Warning: Instance {instance_id} not found")
            return False

        if instance.state != InstanceState.ASSIGNED:
            print(f"Warning: Instance {instance_id} is not in ASSIGNED state (current: {instance.state.name})")
            return False

        instance.state = InstanceState.COMPLETED
        print(f"[TargetManager] Instance {instance_id} marked as COMPLETED")
        return True

    def get_instance(self, instance_id: int) -> Optional[GoalInstance]:
        """
        根据ID获取实例

        Args:
            instance_id: 实例ID

        Returns:
            GoalInstance or None
        """
        for instance in self.fact_table:
            if instance.instance_id == instance_id:
                return instance
        return None

    def get_valid_instances(self) -> List[GoalInstance]:
        """获取所有VALID状态的实例（可供分配）"""
        return [inst for inst in self.fact_table if inst.state == InstanceState.VALID]

    def get_assigned_instances(self) -> List[GoalInstance]:
        """获取所有ASSIGNED状态的实例（UGV正在前往）"""
        return [inst for inst in self.fact_table if inst.state == InstanceState.ASSIGNED]

    def get_first_valid_instance(self) -> Optional[GoalInstance]:
        """
        获取第一个VALID状态的实例
        
        Returns:
            第一个VALID实例，如果没有则返回None
        """
        for instance in self.fact_table:
            if instance.state == InstanceState.VALID:
                return instance
        return None

    def get_statistics(self) -> Dict:
        """获取统计信息"""
        state_counts = {state.name: 0 for state in InstanceState}
        for instance in self.fact_table:
            state_counts[instance.state.name] += 1

        return {
            'total_observations': len(self.cache_table),
            'total_instances': len(self.fact_table),
            'state_counts': state_counts,
            'valid_instances': state_counts['VALID'],
            'assigned_instances': state_counts['ASSIGNED'],
            'completed_instances': state_counts['COMPLETED']
        }

    def save_cache_table(self, filepath: str):
        """
        保存Cache_Table到文件

        Args:
            filepath: 输出文件路径
        """
        with open(filepath, 'w') as f:
            f.write("Cache_Table - Observation History\n")
            f.write("=" * 100 + "\n")
            f.write(f"{'ObsID':<8} {'InstID':<8} {'X (m)':<10} {'Y (m)':<10} {'Z (m)':<10} "
                   f"{'Confidence':<12} {'Timestamp':<12}\n")
            f.write("-" * 100 + "\n")
            
            for stamp in self.cache_table:
                f.write(f"{stamp.obs_id:<8} {stamp.instance_id:<8} "
                       f"{stamp.x:<10.3f} {stamp.y:<10.3f} {stamp.z:<10.3f} "
                       f"{stamp.confidence:<12.3f} {stamp.timestamp:<12}\n")

        print(f"Cache_Table saved to: {filepath}")

    def save_fact_table(self, filepath: str):
        """
        保存Fact_Table到文件

        Args:
            filepath: 输出文件路径
        """
        with open(filepath, 'w') as f:
            f.write("Fact_Table - Target Object Query Database\n")
            f.write("=" * 120 + "\n")
            f.write(f"{'InstID':<8} {'X (m)':<10} {'Y (m)':<10} {'Z (m)':<10} "
                   f"{'Confidence':<12} {'SeenCount':<12} {'State':<12} "
                   f"{'FirstTime':<12} {'LastTime':<12}\n")
            f.write("-" * 120 + "\n")

            sorted_instances = sorted(
                self.fact_table,
                key=lambda inst: inst.seen_count,
                reverse=True
            )

            for instance in sorted_instances:
                f.write(f"{instance.instance_id:<8} "
                       f"{instance.x:<10.3f} {instance.y:<10.3f} {instance.z:<10.3f} "
                       f"{instance.confidence:<12.3f} {instance.seen_count:<12} "
                       f"{instance.state.name:<12} "
                       f"{instance.first_timestamp:<12} {instance.last_timestamp:<12}\n")

        print(f"Fact_Table saved to: {filepath}")

    def print_summary(self):
        """打印管理器状态摘要"""
        stats = self.get_statistics()
        
        print("\n" + "=" * 80)
        print("TargetManager Summary")
        print("=" * 80)
        print(f"Total Observations: {stats['total_observations']}")
        print(f"Total Instances: {stats['total_instances']}")
        print(f"\nInstance States:")
        for state_name, count in stats['state_counts'].items():
            print(f"  {state_name}: {count}")
        print("=" * 80)

        if self.fact_table:
            print("\nFact_Table Contents:")
            print("-" * 80)
            sorted_instances = sorted(
                self.fact_table,
                key=lambda inst: inst.seen_count,
                reverse=True
            )
            for instance in sorted_instances:
                print(f"  {instance}")
            print("-" * 80)
