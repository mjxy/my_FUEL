import numpy as np
import cv2
import open3d as o3d
import torch
import os
import sys

try:
    import rospy
except Exception:  # pragma: no cover
    rospy = None

from mytypes import LocalObservation


class objCenterSelector:
    """
    目标中心选择器类（基于 GroundingDINO + 点云生成）
    
    参考 object_detector.py 的流程：
    1. 从 bbox 生成掩码（基于深度有效性和几何滤波）
    2. 使用掩码从深度图反投影到相机坐标系 3D 点云
    3. 转换到世界坐标系
    4. 创建 LocalObservation 对象，包含点云、bbox、置信度等信息
    
    与 object_detector.py 的区别：
    - 使用 GroundingDINO 的 bbox 而不是 YOLO+SAM
    - 针对单个目标类别，而不是多物体检测
    - 基于 bbox 内的深度有效性生成掩码
    """

    def __init__(self, seman_config=None):
        """
        初始化目标中心选择器

        Args:
            seman_config: ROS参数空间中的 seman 配置（dict），默认为从 ~seman 读取
        """

        if seman_config is None:
            if rospy is None:
                raise RuntimeError(
                    "objCenterSelector requires ROS params (~seman) but rospy is not available"
                )
            seman_config = rospy.get_param('~seman', {})

        if not isinstance(seman_config, dict):
            raise TypeError('seman_config must be a dict')

        self.config = seman_config
        
        # 相机内参
        self.fx = self.config['fx']
        self.fy = self.config['fy']
        self.cx = self.config['cx']
        self.cy = self.config['cy']
        
        # 深度参数
        self.depth_scale = self.config['k_depth_scaling_factor']
        self.depth_min = self.config['depth_filter_mindist']
        self.depth_max = self.config['depth_filter_maxdist']
        
        # 机体到相机的外参 (T_camera_body)
        translation = self.config['body_to_camera']['translation']
        rotation_flat = self.config['body_to_camera']['rotation']
        
        # 构建旋转矩阵 (3x3)
        self.R_camera_body = np.array(rotation_flat).reshape(3, 3)
        self.t_camera_body = np.array(translation).reshape(3, 1)
        
        # 构建变换矩阵 T_camera_body (4x4)
        self.T_camera_body = np.eye(4)
        self.T_camera_body[:3, :3] = self.R_camera_body
        self.T_camera_body[:3, 3] = translation
        
        # 检测 CUDA 是否可用
        self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        
        print(f"objCenterSelector initialized with ROS params (~seman)")
        print(f"Camera intrinsics: fx={self.fx}, fy={self.fy}, cx={self.cx}, cy={self.cy}")
        print(f"Depth range: [{self.depth_min}, {self.depth_max}] m")
        print(f"Device: {self.device}")

    def compute_observations(self, bbox, confidence, rgb_image, depth_image, pose, 
                            timestamp, class_id, target_label,
                            min_points_threshold=100, pcd_sample_ratio=0.3,
                            dbscan_eps=0.05, dbscan_min_points=10,
                            debug=False):
        """
        从 bbox 生成 LocalObservation（参考 object_detector.py 的流程）

        流程：
        1. 从 bbox 生成掩码（基于深度有效性）
        2. 使用掩码从深度图反投影到相机坐标系 3D 点云
        3. 点云采样和聚类滤波（DBSCAN）
        4. 转换到世界坐标系
        5. 创建 Open3D 点云和 bbox
        6. 填充 LocalObservation

        Args:
            bbox: 边界框 [u_min, v_min, u_max, v_max]，如果为None则返回空列表
            confidence: 检测置信度
            rgb_image: RGB图像 (H, W, 3)
            depth_image: 深度图像 (H, W)，单位为毫米或米
            pose: 无人机机体在世界坐标系下的位姿 (4x4变换矩阵)
            timestamp: 时间戳
            class_id: 类别ID
            target_label: 目标标签名称
            min_points_threshold: 最小点数阈值
            pcd_sample_ratio: 点云采样比例
            dbscan_eps: DBSCAN 聚类半径
            dbscan_min_points: DBSCAN 最小点数
            debug: 是否输出调试信息

        Returns:
            List[LocalObservation]: 观测列表（通常只有一个元素，因为是单目标检测）
        """
        # 如果没有有效bbox，返回空列表
        if bbox is None:
            print(f"[objCenterSelector] FAILED: No valid bbox provided (timestamp: {timestamp})")
            return []
        
        # 解析机体位姿
        T_body_world = self._parse_pose(pose)
        
        if debug:
            print(f"\n[DEBUG] Processing bbox for '{target_label}'")
            print(f"  Bbox: {bbox.astype(int).tolist()}")
            print(f"  Confidence: {confidence:.3f}")
        
        # 1. 从 bbox 生成掩码（基于深度有效性）
        mask = self._create_mask_from_bbox(bbox, depth_image, debug=debug)
        
        if mask is None or mask.sum() < min_points_threshold:
            print(f"[objCenterSelector] FAILED at mask stage: mask_sum={mask.sum() if mask is not None else 0}, threshold={min_points_threshold} (timestamp: {timestamp})")
            if mask is not None and debug:
                print(f"  Bbox: {bbox.astype(int).tolist()}")
                u_min, v_min, u_max, v_max = bbox.astype(int)
                u_min, v_min = max(0, u_min), max(0, v_min)
                u_max, v_max = min(depth_image.shape[1], u_max), min(depth_image.shape[0], v_max)
                depth_roi = depth_image[v_min:v_max, u_min:u_max]
                print(f"  Depth ROI shape: {depth_roi.shape}")
                print(f"  Depth ROI stats: min={depth_roi.min():.3f}, max={depth_roi.max():.3f}, mean={depth_roi.mean():.3f}")
                print(f"  Depth scale: {self.depth_scale}")
                print(f"  Depth filter range: [{self.depth_min}, {self.depth_max}]")
                depth_roi_m = depth_roi / self.depth_scale
                valid_mask = (depth_roi_m >= self.depth_min) & (depth_roi_m <= self.depth_max)
                print(f"  Valid depth pixels: {valid_mask.sum()}/{valid_mask.size} ({100*valid_mask.sum()/valid_mask.size:.1f}%)")
            return []
        
        if debug:
            print(f"  Mask valid pixels: {mask.sum()}")
        
        # 2. 使用掩码从深度图反投影到相机坐标系 3D 点云
        points_camera, colors = self._mask_to_pointcloud_camera(
            mask, rgb_image, depth_image, debug=debug
        )
        
        if points_camera is None or len(points_camera) < min_points_threshold:
            print(f"[objCenterSelector] FAILED at backprojection stage: points={len(points_camera) if points_camera is not None else 0}, threshold={min_points_threshold} (timestamp: {timestamp})")
            return []
        
        if debug:
            print(f"  Camera frame points: {len(points_camera)}")
        
        # 3. 点云采样和聚类滤波
        refined_points_camera, refined_colors = self._refine_pointcloud(
            points_camera, colors, 
            sample_ratio=pcd_sample_ratio,
            eps=dbscan_eps,
            min_points=dbscan_min_points,
            debug=debug
        )
        
        if refined_points_camera is None or len(refined_points_camera) < 3:
            print(f"[objCenterSelector] FAILED at refinement stage: refined_points={len(refined_points_camera) if refined_points_camera is not None else 0} (timestamp: {timestamp})")
            return []
        
        if debug:
            print(f"  Refined points: {len(refined_points_camera)}")
        
        # 4. 转换到世界坐标系
        points_world = self._transform_to_world(refined_points_camera, T_body_world)
        
        # 5. 创建 Open3D 点云和 bbox
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points_world)
        pcd.colors = o3d.utility.Vector3dVector(refined_colors)
        
        # 创建 bbox（带保护）
        bbox_3d = self._safe_create_bbox(pcd)
        
        if bbox_3d is None:
            print(f"[objCenterSelector] FAILED at bbox creation stage (timestamp: {timestamp})")
            return []
        
        # 计算距离（相机到 bbox 中心）
        distance = self._compute_distance(bbox_3d, T_body_world)
        
        if debug:
            center = bbox_3d.get_center()
            print(f"  World bbox center: [{center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f}]")
            print(f"  Distance: {distance:.3f} m")
        
        # 6. 创建 LocalObservation
        observation = LocalObservation()
        observation.idx = int(timestamp)  # 使用 timestamp 作为索引
        observation.class_id = class_id
        observation.mask = mask
        observation.xyxy = bbox
        observation.conf = confidence
        observation.pcd = pcd
        observation.bbox = bbox_3d
        observation.distance = distance
        
        # 注意：clip_ft 和 is_low_mobility 需要在外部设置
        # 这里先设置默认值
        observation.clip_ft = np.array([])
        observation.is_low_mobility = False
        
        print(f"[objCenterSelector] SUCCESS: Created LocalObservation for '{target_label}': {len(points_world)} points, distance={distance:.3f}m (timestamp: {timestamp})")
        
        return [observation]

    def _create_mask_from_bbox(self, bbox, depth_image, debug=False):
        """
        从 bbox 创建掩码（基于深度有效性）
        
        Args:
            bbox: 边界框 [u_min, v_min, u_max, v_max]
            depth_image: 深度图像
            debug: 是否输出调试信息
        
        Returns:
            mask: 二值掩码 (H, W)，bool类型
        """
        h, w = depth_image.shape[:2]
        mask = np.zeros((h, w), dtype=bool)
        
        # 提取 bbox 坐标
        u_min, v_min, u_max, v_max = bbox.astype(int)
        
        # 确保边界在图像范围内
        u_min = max(0, u_min)
        v_min = max(0, v_min)
        u_max = min(w, u_max)
        v_max = min(h, v_max)
        
        if u_max <= u_min or v_max <= v_min:
            return None
        
        # 提取 bbox 区域的深度
        depth_roi = depth_image[v_min:v_max, u_min:u_max]
        
        # 转换深度为米
        depth_roi_m = depth_roi / self.depth_scale
        
        # 创建有效深度掩码
        valid_depth_mask = (depth_roi_m >= self.depth_min) & (depth_roi_m <= self.depth_max)
        
        # 将有效区域填充到完整掩码中
        mask[v_min:v_max, u_min:u_max] = valid_depth_mask
        
        if debug:
            total_pixels = (u_max - u_min) * (v_max - v_min)
            valid_pixels = valid_depth_mask.sum()
            print(f"  Mask creation: {valid_pixels}/{total_pixels} valid pixels ({100*valid_pixels/total_pixels:.1f}%)")
        
        return mask
    
    def _mask_to_pointcloud_camera(self, mask, rgb_image, depth_image, debug=False):
        """
        使用掩码从深度图反投影到相机坐标系 3D 点云（参考 object_detector.py 的 mask_depth_to_points）
        
        Args:
            mask: 二值掩码 (H, W)
            rgb_image: RGB图像 (H, W, 3)
            depth_image: 深度图像 (H, W)
            debug: 是否输出调试信息
        
        Returns:
            points_camera: (N, 3) 相机坐标系下的点
            colors: (N, 3) 对应的颜色（归一化到 [0, 1]）
        """
        # 转换为 torch tensor 以加速计算
        depth_tensor = torch.from_numpy(depth_image).to(self.device).float().squeeze()
        mask_tensor = torch.from_numpy(mask).to(self.device).float()
        rgb_tensor = torch.from_numpy(rgb_image).to(self.device).float() / 255.0
        
        # 创建像素坐标网格
        h, w = depth_image.shape[:2]
        v_coords, u_coords = torch.meshgrid(
            torch.arange(h, device=self.device),
            torch.arange(w, device=self.device),
            indexing='ij'
        )
        
        # 应用掩码
        valid_mask = mask_tensor > 0
        u_valid = u_coords[valid_mask]
        v_valid = v_coords[valid_mask]
        depth_valid = depth_tensor[valid_mask]
        
        # 转换深度为米
        depth_valid_m = depth_valid / self.depth_scale
        
        # 反投影到相机坐标系
        x = (u_valid - self.cx) * depth_valid_m / self.fx
        y = (v_valid - self.cy) * depth_valid_m / self.fy
        z = depth_valid_m
        
        # 过滤 Z > 0 的点
        valid_z_mask = z > 0
        x = x[valid_z_mask]
        y = y[valid_z_mask]
        z = z[valid_z_mask]
        
        # 提取对应的颜色
        u_final = u_valid[valid_z_mask]
        v_final = v_valid[valid_z_mask]
        colors = rgb_tensor[v_final, u_final, :]
        
        # 转换回 numpy
        points_camera = torch.stack([x, y, z], dim=1).cpu().numpy()
        colors = colors.cpu().numpy()
        
        if debug:
            print(f"  Backprojection: {len(points_camera)} 3D points")
        
        return points_camera, colors
    
    def _refine_pointcloud(self, points, colors, sample_ratio=0.3, eps=0.05, min_points=10, debug=False):
        """
        点云采样和聚类滤波（参考 object_detector.py 的 refine_points_with_clustering）
        
        Args:
            points: (N, 3) 3D点
            colors: (N, 3) 颜色
            sample_ratio: 采样比例
            eps: DBSCAN 聚类半径
            min_points: DBSCAN 最小点数
            debug: 是否输出调试信息
        
        Returns:
            refined_points: 精炼后的点
            refined_colors: 精炼后的颜色
        """
        # 1. 随机采样
        num_points = len(points)
        if sample_ratio < 1.0:
            sample_count = int(num_points * sample_ratio)
            sample_indices = np.random.choice(num_points, sample_count, replace=False)
            points_sampled = points[sample_indices]
            colors_sampled = colors[sample_indices]
        else:
            points_sampled = points
            colors_sampled = colors
        
        if debug:
            print(f"  Sampling: {len(points_sampled)}/{num_points} points ({sample_ratio*100:.0f}%)")
        
        # 2. DBSCAN 聚类
        from sklearn.cluster import DBSCAN
        
        clustering = DBSCAN(eps=eps, min_samples=min_points).fit(points_sampled)
        labels = clustering.labels_
        
        # 找到最大的簇（排除噪声点 label=-1）
        unique_labels = np.unique(labels)
        unique_labels = unique_labels[unique_labels != -1]
        
        if len(unique_labels) == 0:
            # 没有有效簇，返回所有点
            if debug:
                print(f"  DBSCAN: No valid clusters, keeping all points")
            return points_sampled, colors_sampled
        
        # 找到最大簇
        largest_cluster_label = None
        largest_cluster_size = 0
        for label in unique_labels:
            cluster_size = np.sum(labels == label)
            if cluster_size > largest_cluster_size:
                largest_cluster_size = cluster_size
                largest_cluster_label = label
        
        # 提取最大簇的点
        cluster_mask = labels == largest_cluster_label
        refined_points = points_sampled[cluster_mask]
        refined_colors = colors_sampled[cluster_mask]
        
        if debug:
            print(f"  DBSCAN: {len(unique_labels)} clusters, largest={largest_cluster_size} points")
            print(f"  Refined: {len(refined_points)} points")
        
        return refined_points, refined_colors
    
    def _transform_to_world(self, points_camera, T_body_world):
        """
        将点从相机坐标系转换到世界坐标系
        
        流程：相机系 -> 机体系 -> 世界系
        
        Args:
            points_camera: (N, 3) 相机坐标系下的点
            T_body_world: 机体到世界的变换矩阵 (4x4)
        
        Returns:
            points_world: (N, 3) 世界坐标系下的点
        """
        # 相机系 -> 机体系
        points_body = self._transform_camera_to_body(points_camera)
        
        # 机体系 -> 世界系
        points_world = self._transform_body_to_world(points_body, T_body_world)
        
        return points_world
    
    def _safe_create_bbox(self, pcd):
        """
        安全地创建 3D bbox（参考 object_detector.py 的 safe_create_bbox）
        
        Args:
            pcd: Open3D 点云
        
        Returns:
            bbox: Open3D AxisAlignedBoundingBox 或 None
        """
        try:
            if len(pcd.points) < 3:
                return None
            
            bbox = pcd.get_axis_aligned_bounding_box()
            
            # 检查 bbox 是否有效
            extent = bbox.get_extent()
            if np.any(np.isnan(extent)) or np.any(np.isinf(extent)):
                return None
            
            return bbox
        except Exception as e:
            print(f"Warning: Failed to create bbox: {e}")
            return None
    
    def _compute_distance(self, bbox_3d, T_body_world):
        """
        计算相机到 bbox 中心的距离
        
        Args:
            bbox_3d: Open3D AxisAlignedBoundingBox
            T_body_world: 机体到世界的变换矩阵 (4x4)
        
        Returns:
            distance: 距离（米）
        """
        # bbox 中心在世界坐标系
        bbox_center = np.array(bbox_3d.get_center())
        
        # 相机位置在世界坐标系（机体位置）
        camera_position = T_body_world[:3, 3]
        
        # 计算欧氏距离
        distance = np.linalg.norm(bbox_center - camera_position)
        
        return distance
    
    def _parse_pose(self, pose):
        """
        解析位姿为4x4变换矩阵

        Args:
            pose: 4x4矩阵 或 7维向量 [x, y, z, qx, qy, qz, qw]

        Returns:
            T: 4x4变换矩阵
        """
        if isinstance(pose, np.ndarray):
            if pose.shape == (4, 4):
                return pose
            elif pose.shape == (7,):
                # 从位置和四元数构建变换矩阵
                position = pose[:3]
                quaternion = pose[3:]  # [qx, qy, qz, qw]
                R = self._quaternion_to_rotation_matrix(quaternion)
                T = np.eye(4)
                T[:3, :3] = R
                T[:3, 3] = position
                return T
        
        raise ValueError("pose must be 4x4 matrix or 7D vector [x,y,z,qx,qy,qz,qw]")

    def _quaternion_to_rotation_matrix(self, q):
        """
        四元数转旋转矩阵

        Args:
            q: 四元数 [qx, qy, qz, qw]

        Returns:
            R: 3x3旋转矩阵
        """
        qx, qy, qz, qw = q
        R = np.array([
            [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qw*qz), 2*(qx*qz + qw*qy)],
            [2*(qx*qy + qw*qz), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qw*qx)],
            [2*(qx*qz - qw*qy), 2*(qy*qz + qw*qx), 1 - 2*(qx**2 + qy**2)]
        ])
        return R

    def _sample_pixels_in_bbox(self, bbox, sample_ratio, min_samples, max_samples, use_grid=True):
        """
        在边界框ROI内采样像素（支持网格采样以提高稳定性）

        Args:
            bbox: 边界框 [u_min, v_min, u_max, v_max]
            sample_ratio: 采样比例
            min_samples: 最小采样数
            max_samples: 最大采样数
            use_grid: 是否使用网格采样（更稳定）

        Returns:
            sampled_pixels: (N, 2) 数组，每行为 [u, v]
        """
        u_min, v_min, u_max, v_max = bbox.astype(int)
        
        # 确保边界框有效
        if u_max <= u_min or v_max <= v_min:
            return np.array([])
        
        # 计算bbox内的总像素数
        bbox_width = u_max - u_min
        bbox_height = v_max - v_min
        total_pixels = bbox_width * bbox_height
        
        if total_pixels == 0:
            return np.array([])
        
        # 根据bbox面积决定采样数量
        num_samples = int(total_pixels * sample_ratio)
        num_samples = max(min_samples, min(num_samples, max_samples))
        num_samples = min(num_samples, total_pixels)
        
        if use_grid:
            # 使用网格采样，更稳定
            grid_size = int(np.sqrt(num_samples))
            u_step = max(1, bbox_width // grid_size)
            v_step = max(1, bbox_height // grid_size)
            
            # 生成网格点
            sampled_pixels = []
            for v in range(v_min, v_max, v_step):
                for u in range(u_min, u_max, u_step):
                    sampled_pixels.append([u, v])
            
            sampled_pixels = np.array(sampled_pixels)
            
            # 如果网格点不够，补充随机采样
            if len(sampled_pixels) < min_samples:
                remaining = min_samples - len(sampled_pixels)
                u_coords = np.random.randint(u_min, u_max, remaining)
                v_coords = np.random.randint(v_min, v_max, remaining)
                extra_pixels = np.column_stack([u_coords, v_coords])
                sampled_pixels = np.vstack([sampled_pixels, extra_pixels])
        else:
            # 随机采样
            u_coords = np.random.randint(u_min, u_max, num_samples)
            v_coords = np.random.randint(v_min, v_max, num_samples)
            sampled_pixels = np.column_stack([u_coords, v_coords])
        
        return sampled_pixels

    def _filter_valid_depth(self, pixels, depth_image):
        """
        筛选深度有效的像素点

        Args:
            pixels: (N, 2) 像素坐标 [u, v]
            depth_image: 深度图像

        Returns:
            valid_pixels: 有效像素坐标
            valid_depths: 对应的深度值（米）
        """
        valid_pixels = []
        valid_depths = []
        
        for pixel in pixels:
            u, v = pixel
            depth_raw = depth_image[v, u]
            
            # 转换为米
            depth_m = depth_raw / self.depth_scale
            
            # 检查深度是否在有效范围内
            if self.depth_min <= depth_m <= self.depth_max:
                valid_pixels.append([u, v])
                valid_depths.append(depth_m)
        
        return np.array(valid_pixels), np.array(valid_depths)

    def _backproject_to_camera(self, pixels, depths):
        """
        使用相机内参将像素反投影到相机坐标系

        Args:
            pixels: (N, 2) 像素坐标 [u, v]
            depths: (N,) 深度值（米）

        Returns:
            points_camera: (N, 3) 相机坐标系下的3D点
        """
        u = pixels[:, 0]
        v = pixels[:, 1]
        
        # 针孔相机模型反投影
        x = (u - self.cx) * depths / self.fx
        y = (v - self.cy) * depths / self.fy
        z = depths
        
        points_camera = np.column_stack([x, y, z])
        return points_camera

    def _transform_camera_to_body(self, points_camera):
        """
        将点从相机坐标系转换到机体坐标系

        Args:
            points_camera: (N, 3) 相机坐标系下的点

        Returns:
            points_body: (N, 3) 机体坐标系下的点
        """
        # 转换为齐次坐标
        N = points_camera.shape[0]
        points_camera_homo = np.hstack([points_camera, np.ones((N, 1))])
        
        # 应用变换 T_camera_body
        # 注意：T_camera_body 是从机体到相机的变换，需要求逆
        T_body_camera = np.linalg.inv(self.T_camera_body)
        points_body_homo = (T_body_camera @ points_camera_homo.T).T
        
        return points_body_homo[:, :3]

    def _transform_body_to_world(self, points_body, T_body_world):
        """
        将点从机体坐标系转换到世界坐标系

        Args:
            points_body: (N, 3) 机体坐标系下的点
            T_body_world: 机体到世界的变换矩阵 (4x4)

        Returns:
            points_world: (N, 3) 世界坐标系下的点
        """
        N = points_body.shape[0]
        points_body_homo = np.hstack([points_body, np.ones((N, 1))])
        
        points_world_homo = (T_body_world @ points_body_homo.T).T
        
        return points_world_homo[:, :3]

    def _geometric_robust_filter(self, points, z_bin_size=0.05, z_tolerance=0.10, trim_percent=20, debug=False):
        """
        几何稳健性滤波：Z向一维密度峰值 + Trimmed Mean
        
        由于bbox包含背景点，需要更强的滤波策略：
        1. Z向一维密度峰值滤波：找到深度方向的密度峰值，剔除前后景
        2. 距离百分位数滤波：基于到中位数中心的距离进行二次滤波
        
        Args:
            points: (N, 3) 3D点云
            z_bin_size: Z向直方图bin大小（米，默认0.05 = 5cm）
            z_tolerance: Z向峰值容差（米，默认0.10 = 10cm）
            trim_percent: 距离百分位数阈值（默认20，保留80%的点）
            debug: 是否输出调试信息

        Returns:
            inlier_points: 内点集合
        """
        if len(points) < 3:
            return points
        
        # ========== 阶段1: Z向一维密度峰值滤波 ==========
        z_coords = points[:, 2]
        
        # 构建一维直方图
        z_min, z_max = z_coords.min(), z_coords.max()
        num_bins = max(5, int((z_max - z_min) / z_bin_size))
        hist, bin_edges = np.histogram(z_coords, bins=num_bins)
        
        # 找到最大密度的bin（峰值）
        peak_bin_idx = np.argmax(hist)
        z_peak = (bin_edges[peak_bin_idx] + bin_edges[peak_bin_idx + 1]) / 2
        
        if debug:
            print(f"[DEBUG] Z-direction density peak filtering:")
            print(f"  Z range: [{z_min:.3f}, {z_max:.3f}] m")
            print(f"  Num bins: {num_bins}, Bin size: {z_bin_size:.3f} m")
            print(f"  Peak bin index: {peak_bin_idx}, Peak Z: {z_peak:.3f} m")
            print(f"  Peak density: {hist[peak_bin_idx]}/{len(points)} points")
        
        # 只保留 |Z - Z_peak| < z_tolerance 的点
        z_mask = np.abs(z_coords - z_peak) < z_tolerance
        points_z_filtered = points[z_mask]
        
        if debug:
            print(f"  Z-filtering retained: {len(points_z_filtered)}/{len(points)} points ({100*len(points_z_filtered)/len(points):.1f}%)")
        
        if len(points_z_filtered) < 3:
            if debug:
                print(f"  Warning: Too few points after Z-filtering, relaxing tolerance")
            # 放宽容差
            z_tolerance_relaxed = z_tolerance * 2
            z_mask = np.abs(z_coords - z_peak) < z_tolerance_relaxed
            points_z_filtered = points[z_mask]
            if debug:
                print(f"  Relaxed Z-filtering retained: {len(points_z_filtered)}/{len(points)} points")
        
        # ========== 阶段2: 距离百分位数滤波 ==========
        # 计算到中位数中心的距离
        center_median = np.median(points_z_filtered, axis=0)
        distances = np.linalg.norm(points_z_filtered - center_median, axis=1)
        
        # 使用百分位数作为阈值
        threshold_percentile = np.percentile(distances, 100 - trim_percent)
        
        if debug:
            print(f"[DEBUG] Distance percentile filtering:")
            print(f"  Median center: [{center_median[0]:.3f}, {center_median[1]:.3f}, {center_median[2]:.3f}]")
            print(f"  Distance percentiles:")
            print(f"    50th: {np.percentile(distances, 50):.3f} m")
            print(f"    75th: {np.percentile(distances, 75):.3f} m")
            print(f"    80th: {threshold_percentile:.3f} m (threshold)")
            print(f"    90th: {np.percentile(distances, 90):.3f} m")
            print(f"    95th: {np.percentile(distances, 95):.3f} m")
        
        # 使用百分位数阈值
        distance_mask = distances <= threshold_percentile
        inlier_points = points_z_filtered[distance_mask]
        
        if debug:
            print(f"  Distance filtering retained: {len(inlier_points)}/{len(points_z_filtered)} points ({100*len(inlier_points)/len(points_z_filtered):.1f}%)")
            print(f"  Overall retention: {len(inlier_points)}/{len(points)} points ({100*len(inlier_points)/len(points):.1f}%)")
        
        # 如果剩余点太少，使用更宽松的阈值
        if len(inlier_points) < 10:
            if debug:
                print(f"  Warning: Too few inliers, using 95th percentile instead")
            threshold_percentile = np.percentile(distances, 95)
            distance_mask = distances <= threshold_percentile
            inlier_points = points_z_filtered[distance_mask]
            if debug:
                print(f"  Relaxed filtering retained: {len(inlier_points)}/{len(points_z_filtered)} points")
        
        return inlier_points
    
    def _trimmed_mean(self, points, trim_percent=20):
        """
        计算Trimmed Mean中心（去除极值后的均值）
        
        对X、Y、Z分别：
        1. 计算到中位数的距离
        2. 去掉距离最大的 trim_percent% 的点
        3. 计算剩余点的均值
        
        Args:
            points: (N, 3) 3D点云
            trim_percent: 去除的百分比（默认20，即去掉距离最大的20%）
        
        Returns:
            center: (3,) 中心坐标
        """
        if len(points) < 3:
            return np.mean(points, axis=0)
        
        # 计算到中位数中心的距离
        center_median = np.median(points, axis=0)
        distances = np.linalg.norm(points - center_median, axis=1)
        
        # 计算保留的阈值
        threshold_percentile = np.percentile(distances, 100 - trim_percent)
        
        # 保留距离较小的点
        mask = distances <= threshold_percentile
        trimmed_points = points[mask]
        
        # 计算均值
        center = np.mean(trimmed_points, axis=0)
        
        return center
