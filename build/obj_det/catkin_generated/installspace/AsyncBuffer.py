#!/usr/bin/env python3
"""
AsyncBuffer - 异步缓存队列类

维护两个缓存队列：
1. RawQueue: 数据集缓存队列，存储原始传感器数据
2. SemanticQueue: 语义缓存队列，存储语义推理结果

特性：
- 统一锁策略（线程安全）
- 支持最大长度限制
- 支持 drop_oldest 策略（队列满时丢弃最旧数据）
"""

import threading
from collections import deque
from typing import Dict, Optional, Any


class AsyncBuffer:
    """
    异步缓存队列管理器
    
    维护两个独立的FIFO队列：
    - RawQueue: 存储 {rgb, depth, pose, timestamp} 原始数据
    - SemanticQueue: 存储 {bbox, confidence, depth, pose, timestamp} 语义结果
    """

    def __init__(self, raw_maxlen: int = 100, semantic_maxlen: int = 50, drop_oldest: bool = True):
        """
        初始化异步缓存队列

        Args:
            raw_maxlen: RawQueue最大长度（默认100）
            semantic_maxlen: SemanticQueue最大长度（默认50）
            drop_oldest: 队列满时是否丢弃最旧数据（默认True）
        """
        self.raw_maxlen = raw_maxlen
        self.semantic_maxlen = semantic_maxlen
        self.drop_oldest = drop_oldest

        # 数据集缓存队列（原始传感器数据）
        self.raw_queue = deque(maxlen=raw_maxlen if drop_oldest else None)
        self.raw_lock = threading.Lock()

        # 语义缓存队列（语义推理结果）
        self.semantic_queue = deque(maxlen=semantic_maxlen if drop_oldest else None)
        self.semantic_lock = threading.Lock()

        # 统计信息
        self.raw_dropped_count = 0
        self.semantic_dropped_count = 0

        print(f"AsyncBuffer initialized:")
        print(f"  RawQueue max length: {raw_maxlen}")
        print(f"  SemanticQueue max length: {semantic_maxlen}")
        print(f"  Drop oldest: {drop_oldest}")

    # ==================== RawQueue 操作 ====================

    def push_raw(self, data: Dict[str, Any]) -> bool:
        """
        向RawQueue添加原始数据

        Args:
            data: 包含 {rgb, depth, pose, timestamp} 的字典

        Returns:
            bool: 是否成功添加（如果队列满且不drop_oldest则返回False）
        """
        with self.raw_lock:
            # 检查队列是否已满（仅在不使用drop_oldest时）
            if not self.drop_oldest and self.raw_maxlen > 0 and len(self.raw_queue) >= self.raw_maxlen:
                self.raw_dropped_count += 1
                # 队列满时返回 False，调用者应该处理这种情况
                return False

            # 如果使用drop_oldest，deque会自动丢弃最旧数据
            if self.drop_oldest and self.raw_maxlen > 0 and len(self.raw_queue) >= self.raw_maxlen:
                self.raw_dropped_count += 1

            self.raw_queue.append(data)
            return True

    def pop_raw(self) -> Optional[Dict[str, Any]]:
        """
        从RawQueue取出最旧的数据（FIFO）

        Returns:
            dict or None: 数据字典，如果队列为空则返回None
        """
        with self.raw_lock:
            if len(self.raw_queue) == 0:
                return None
            return self.raw_queue.popleft()

    def peek_raw(self) -> Optional[Dict[str, Any]]:
        """
        查看RawQueue最旧的数据（不移除）

        Returns:
            dict or None: 数据字典，如果队列为空则返回None
        """
        with self.raw_lock:
            if len(self.raw_queue) == 0:
                return None
            return self.raw_queue[0]

    def raw_size(self) -> int:
        """获取RawQueue当前大小"""
        with self.raw_lock:
            return len(self.raw_queue)

    def raw_is_empty(self) -> bool:
        """检查RawQueue是否为空"""
        with self.raw_lock:
            return len(self.raw_queue) == 0

    def clear_raw(self):
        """清空RawQueue"""
        with self.raw_lock:
            self.raw_queue.clear()

    def clear_raw_queue(self):
        """清空RawQueue（别名方法，用于finish_procedure）"""
        self.clear_raw()

    # ==================== SemanticQueue 操作 ====================

    def push_semantic(self, data: Dict[str, Any]) -> bool:
        """
        向SemanticQueue添加语义结果

        Args:
            data: 包含 {bbox, confidence, depth, pose, timestamp} 的字典

        Returns:
            bool: 是否成功添加（如果队列满且不drop_oldest则返回False）
        """
        with self.semantic_lock:
            # 检查队列是否已满（仅在不使用drop_oldest时）
            if not self.drop_oldest and len(self.semantic_queue) >= self.semantic_maxlen:
                self.semantic_dropped_count += 1
                return False

            # 如果使用drop_oldest，deque会自动丢弃最旧数据
            if self.drop_oldest and len(self.semantic_queue) >= self.semantic_maxlen:
                self.semantic_dropped_count += 1

            self.semantic_queue.append(data)
            return True

    def pop_semantic(self) -> Optional[Dict[str, Any]]:
        """
        从SemanticQueue取出最旧的数据（FIFO）

        Returns:
            dict or None: 数据字典，如果队列为空则返回None
        """
        with self.semantic_lock:
            if len(self.semantic_queue) == 0:
                return None
            return self.semantic_queue.popleft()

    def peek_semantic(self) -> Optional[Dict[str, Any]]:
        """
        查看SemanticQueue最旧的数据（不移除）

        Returns:
            dict or None: 数据字典，如果队列为空则返回None
        """
        with self.semantic_lock:
            if len(self.semantic_queue) == 0:
                return None
            return self.semantic_queue[0]

    def semantic_size(self) -> int:
        """获取SemanticQueue当前大小"""
        with self.semantic_lock:
            return len(self.semantic_queue)

    def semantic_is_empty(self) -> bool:
        """检查SemanticQueue是否为空"""
        with self.semantic_lock:
            return len(self.semantic_queue) == 0

    def clear_semantic(self):
        """清空SemanticQueue"""
        with self.semantic_lock:
            self.semantic_queue.clear()

    # ==================== 统计信息 ====================

    def get_statistics(self) -> Dict[str, Any]:
        """
        获取缓存队列统计信息

        Returns:
            dict: 包含队列大小、丢弃计数等信息
        """
        with self.raw_lock:
            raw_size = len(self.raw_queue)
        with self.semantic_lock:
            semantic_size = len(self.semantic_queue)

        return {
            'raw_queue_size': raw_size,
            'raw_queue_maxlen': self.raw_maxlen,
            'raw_dropped_count': self.raw_dropped_count,
            'semantic_queue_size': semantic_size,
            'semantic_queue_maxlen': self.semantic_maxlen,
            'semantic_dropped_count': self.semantic_dropped_count
        }

    def print_statistics(self):
        """打印统计信息"""
        stats = self.get_statistics()
        print("\n" + "=" * 60)
        print("AsyncBuffer Statistics")
        print("=" * 60)
        print(f"RawQueue: {stats['raw_queue_size']}/{stats['raw_queue_maxlen']} "
              f"(dropped: {stats['raw_dropped_count']})")
        print(f"SemanticQueue: {stats['semantic_queue_size']}/{stats['semantic_queue_maxlen']} "
              f"(dropped: {stats['semantic_dropped_count']})")
        print("=" * 60)

    def is_all_empty(self) -> bool:
        """
        检查所有队列是否都为空（用于离线模式退出判断）

        Returns:
            bool: 如果RawQueue和SemanticQueue都为空则返回True
        """
        return self.raw_is_empty() and self.semantic_is_empty()
