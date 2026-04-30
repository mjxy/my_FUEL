import os
import sys
import cv2
import numpy as np
import torch
from typing import Optional, List

try:
    import rospy
    cv2.ocl.setUseOpenCL(False)
except Exception:
    pass

# 关键修复：检测scipy是否已被其他模块导入
# 如果scipy已导入（如ROSDataIngestion），则会导致段错误
# 解决方案：确保GroundingDINO在scipy之前导入
# 参考：SEGFAULT_FIX_SUMMARY.md
_scipy_already_loaded = 'scipy' in sys.modules or 'scipy.spatial.transform' in sys.modules

if _scipy_already_loaded:
    import warnings
    # warnings.warn(
    #     "scipy已被导入，这可能导致与GroundingDINO的冲突。"
    #     "建议在导入SemanticDetector之前不要导入scipy相关模块。",
    #     RuntimeWarning
    # )

from groundingdino.util.inference import Model


class SemanticDetector:
    """
    简化的语义识别类（无SAM版本）：
    - GroundingDINO常驻GPU，对每帧快速检测
    - 输出最高置信度的边界框（bbox）而不是分割掩码
    - 显存占用大幅降低（~1GB vs ~4GB）
    - 推理速度提升5-10倍
    """

    def __init__(
        self,
        config=None,
        detector_type: str = "yolo_world",
        yolo_checkpoint: Optional[str] = None,
        yolo_iou: float = 0.7,
        config_path="/home/muye/catkin_ws/GSA_goal/GroundingDINO/groundingdino/config/GroundingDINO_SwinT_OGC.py",
        checkpoint_path="/home/muye/catkin_ws/GSA_goal/models/groundingdino_swint_ogc.pth",
        box_threshold=0.75,
        text_threshold=0.75,
        max_bbox_ratio=0.98,
        device=None,
    ):
        """
        初始化语义检测器

        Args:
            config_path: GroundingDINO配置文件路径
            checkpoint_path: GroundingDINO权重文件路径
            box_threshold: 边界框置信度阈值
            text_threshold: 文本匹配置信度阈值
        """
        config_device = None
        self.allow_cpu_fallback = True
        self.model_config_path = config_path
        self.model_checkpoint_path = checkpoint_path
        self.detector_type = str(detector_type or "").strip().lower() or "yolo_world"
        self.yolo_checkpoint = yolo_checkpoint
        self.yolo_iou = float(yolo_iou)
        self._yolo_last_classes: Optional[List[str]] = None

        if config is not None:
            if not isinstance(config, dict):
                raise TypeError("config must be a dict if provided")
            detector_type = config.get('detector_type', config.get('semantic_detector_type', detector_type))
            if detector_type is not None:
                self.detector_type = str(detector_type).strip().lower()
            yolo_checkpoint = config.get('yolo_checkpoint', config.get('yolo_world_checkpoint', yolo_checkpoint))
            if yolo_checkpoint is not None:
                self.yolo_checkpoint = yolo_checkpoint
            self.yolo_iou = float(config.get('yolo_iou', config.get('yolo_iou_threshold', self.yolo_iou)))
            config_path = config.get(
                'groundingdino_config',
                config.get('config_path', config.get('model_config_path', config_path)),
            )
            checkpoint_path = config.get(
                'groundingdino_checkpoint',
                config.get('checkpoint_path', checkpoint_path),
            )
            box_threshold = config.get('box_threshold', box_threshold)
            text_threshold = config.get('text_threshold', text_threshold)
            max_bbox_ratio = config.get(
                'max_bbox_ratio',
                config.get('max_bbox_area_ratio', max_bbox_ratio),
            )
            config_device = config.get('device', config.get('semantic_device', None))
            self.allow_cpu_fallback = config.get(
                'allow_cpu_fallback',
                config.get('models_allow_cpu_fallback', self.allow_cpu_fallback),
            )

        force_cpu = os.environ.get('OBJ_DET_FORCE_CPU', '0').strip() == '1'
        env_device = os.environ.get('OBJ_DET_DEVICE', '').strip().lower()
        explicit_device = (device or config_device or '').strip().lower()

        def resolve_device(preferred):
            if preferred in ('cpu', 'cuda'):
                if preferred == 'cuda' and not torch.cuda.is_available():
                    return torch.device('cpu')
                return torch.device(preferred)
            return None

        self.device = (
            resolve_device(explicit_device)
            or resolve_device(env_device)
            or (torch.device('cpu') if force_cpu else None)
        )

        if self.device is None:
            self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
        env_allow_cpu = os.environ.get('OBJ_DET_ALLOW_CPU_FALLBACK', '').strip().lower()
        if env_allow_cpu in ('0', 'false', 'no'):
            self.allow_cpu_fallback = False
        elif env_allow_cpu in ('1', 'true', 'yes'):
            self.allow_cpu_fallback = True

        self.model_config_path = config_path
        self.model_checkpoint_path = checkpoint_path

        self.box_threshold = box_threshold
        self.text_threshold = text_threshold
        self.max_bbox_ratio = max(0.0, min(1.0, max_bbox_ratio))
        
        # 统计信息
        self.stats = {
            'dino_detections': 0,
            'yolo_detections': 0,
            'frames_processed': 0
        }

        if self.detector_type in {"yolo_world", "yolo", "yoloworld"}:
            ckpt = (self.yolo_checkpoint or os.environ.get('OBJ_DET_YOLO_CHECKPOINT', '').strip())
            if not ckpt:
                self.detector_type = "grounding_dino"

        self._load_model()

    def detect(self, data_input, target_label, obj_center_selector=None):
        """
        简化的检测流程（适配 objCenterSelector）：
        1. GroundingDINO快速检测（每帧）
        2. 返回检测结果（bbox + confidence）
        3. 如果提供 obj_center_selector，则生成 LocalObservation

        Args:
            data_input: DataInput 对象（包含 color, depth, pose, time_stamp 等）
            target_label: 目标物体标签（如"table"）
            obj_center_selector: objCenterSelector 实例（可选）

        Returns:
            dict: {
                'bbox': 边界框 [u_min, v_min, u_max, v_max]，如果未检测到则为None
                'confidence': 检测置信度，如果未检测到则为0.0
                'observations': List[LocalObservation]，如果提供了 obj_center_selector
            }
        """
        self.stats['frames_processed'] += 1

        if self.detector_type in {"yolo_world", "yolo", "yoloworld"}:
            return self._detect_yolo(
                data_input=data_input,
                target_label=target_label,
                obj_center_selector=obj_center_selector,
            )
        
        rgb_image = data_input.color
        depth_image = data_input.depth
        pose = data_input.pose
        timestamp = data_input.time_stamp
        
        # 确保输入是numpy数组
        if not isinstance(rgb_image, np.ndarray):
            print(f"Error: rgb_image must be a numpy array")
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        # 如果是RGB格式，转换为BGR用于GroundingDINO
        if len(rgb_image.shape) == 3 and rgb_image.shape[2] == 3:
            image_bgr = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        else:
            image_bgr = rgb_image

        # ========== GroundingDINO检测（常驻GPU） ==========
        try:
            detections = self.model.predict_with_classes(
                image=image_bgr,
                classes=[target_label],
                box_threshold=self.box_threshold,
                text_threshold=self.text_threshold
            )
        except torch.cuda.OutOfMemoryError as oom:
            if self._handle_cuda_oom(oom):
                detections = self.model.predict_with_classes(
                    image=image_bgr,
                    classes=[target_label],
                    box_threshold=self.box_threshold,
                    text_threshold=self.text_threshold
                )
            else:
                raise

        # 如果没有检测到目标，返回None
        if len(detections.xyxy) == 0:
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = detections.xyxy
        confidences = detections.confidence if hasattr(detections, "confidence") else None

        if confidences is None or len(confidences) != len(boxes):
            confidences = np.ones((len(boxes),), dtype=np.float32)

        keep = np.array(confidences) >= float(self.box_threshold)
        boxes = boxes[keep]
        confidences = np.array(confidences)[keep]

        if len(boxes) == 0:
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        # 过滤掉几乎覆盖整个图像的bbox（认为检测异常）
        h, w = rgb_image.shape[:2]
        image_area = float(max(1, h * w))
        box_w = np.clip(boxes[:, 2] - boxes[:, 0], a_min=0, a_max=None)
        box_h = np.clip(boxes[:, 3] - boxes[:, 1], a_min=0, a_max=None)
        box_area = box_w * box_h
        area_ratio = box_area / image_area

        valid_mask = area_ratio < self.max_bbox_ratio
        if not np.any(valid_mask):
            print(
                f"[DINO] All detections rejected (area_ratio >= {self.max_bbox_ratio:.2f}) "
                f"(ts={timestamp})"
            )
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = boxes[valid_mask]
        confidences = confidences[valid_mask]

        # 排除宽/高超过图像98%的bbox（通常是误检或裁剪错误）
        box_w = np.clip(boxes[:, 2] - boxes[:, 0], a_min=0, a_max=None)
        box_h = np.clip(boxes[:, 3] - boxes[:, 1], a_min=0, a_max=None)
        max_width = float(max(1, w))
        max_height = float(max(1, h))
        oversized_mask = (box_w / max_width) < 0.98
        oversized_mask &= (box_h / max_height) < 0.98

        if not np.any(oversized_mask):
            print(
                f"[DINO] All detections rejected (bbox width/height >= 98% of image) "
                f"(ts={timestamp})"
            )
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = boxes[oversized_mask]
        confidences = confidences[oversized_mask]

        # 排除与图像同宽/同高的bbox（通常是误检或裁剪错误）
        box_w = np.clip(boxes[:, 2] - boxes[:, 0], a_min=0, a_max=None)
        box_h = np.clip(boxes[:, 3] - boxes[:, 1], a_min=0, a_max=None)
        full_width = np.isclose(box_w, float(w), atol=1e-3)
        full_height = np.isclose(box_h, float(h), atol=1e-3)
        full_span_mask = ~(full_width | full_height)

        if not np.any(full_span_mask):
            print(
                f"[DINO] All detections rejected (full-width/height bbox) (ts={timestamp})"
            )
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = boxes[full_span_mask]
        confidences = confidences[full_span_mask]

        self.stats['dino_detections'] += 1
        
        # 选择置信度最高的边界框
        best_idx = int(np.argmax(confidences))
        best_box = boxes[best_idx]
        best_confidence = float(confidences[best_idx])

        print(
            f"[DINO] Detected '{target_label}' n={len(boxes)} max_conf={best_confidence:.3f} "
            f"bbox={best_box.astype(int).tolist()} (ts={timestamp})"
        )

        result = {
            'bbox': best_box,
            'confidence': best_confidence,
            'observations': []
        }

        # 如果提供了 obj_center_selector，生成 LocalObservation
        if obj_center_selector is not None:
            observations = obj_center_selector.compute_observations(
                bbox=best_box,
                confidence=best_confidence,
                rgb_image=rgb_image,
                depth_image=depth_image,
                pose=pose,
                timestamp=timestamp,
                class_id=0,  # 单目标检测，class_id 固定为 0
                target_label=target_label,
                debug=False
            )
            result['observations'] = observations

        return result

    def _detect_yolo(self, data_input, target_label, obj_center_selector=None):
        rgb_image = data_input.color
        depth_image = data_input.depth
        pose = data_input.pose
        timestamp = data_input.time_stamp

        if not isinstance(rgb_image, np.ndarray):
            print("Error: rgb_image must be a numpy array")
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        if len(rgb_image.shape) == 3 and rgb_image.shape[2] == 3:
            image_bgr = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        else:
            image_bgr = rgb_image

        if hasattr(self.model, "set_classes"):
            desired = [str(target_label)]
            if self._yolo_last_classes != desired:
                try:
                    self.model.set_classes(desired)
                    self._yolo_last_classes = desired
                except Exception:
                    self._yolo_last_classes = None

        try:
            results = self.model.predict(
                source=image_bgr,
                conf=float(self.box_threshold),
                iou=float(self.yolo_iou),
                verbose=False,
                device=self.device.type,
            )
        except torch.cuda.OutOfMemoryError as oom:
            if self._handle_cuda_oom(oom):
                results = self.model.predict(
                    source=image_bgr,
                    conf=float(self.box_threshold),
                    iou=float(self.yolo_iou),
                    verbose=False,
                    device=self.device.type,
                )
            else:
                raise

        if not results:
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        res = results[0]
        if res.boxes is None or len(res.boxes) == 0:
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = res.boxes.xyxy.detach().cpu().numpy()
        confidences = res.boxes.conf.detach().cpu().numpy()

        keep = np.array(confidences) >= float(self.box_threshold)
        boxes = boxes[keep]
        confidences = np.array(confidences)[keep]

        if len(boxes) == 0:
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        h, w = rgb_image.shape[:2]
        image_area = float(max(1, h * w))
        box_w = np.clip(boxes[:, 2] - boxes[:, 0], a_min=0, a_max=None)
        box_h = np.clip(boxes[:, 3] - boxes[:, 1], a_min=0, a_max=None)
        box_area = box_w * box_h
        area_ratio = box_area / image_area

        valid_mask = area_ratio < self.max_bbox_ratio
        if not np.any(valid_mask):
            print(
                f"[YOLO] All detections rejected (area_ratio >= {self.max_bbox_ratio:.2f}) "
                f"(ts={timestamp})"
            )
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = boxes[valid_mask]
        confidences = confidences[valid_mask]

        box_w = np.clip(boxes[:, 2] - boxes[:, 0], a_min=0, a_max=None)
        box_h = np.clip(boxes[:, 3] - boxes[:, 1], a_min=0, a_max=None)
        max_width = float(max(1, w))
        max_height = float(max(1, h))
        oversized_mask = (box_w / max_width) < 0.98
        oversized_mask &= (box_h / max_height) < 0.98

        if not np.any(oversized_mask):
            print(
                f"[YOLO] All detections rejected (bbox width/height >= 98% of image) "
                f"(ts={timestamp})"
            )
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = boxes[oversized_mask]
        confidences = confidences[oversized_mask]

        box_w = np.clip(boxes[:, 2] - boxes[:, 0], a_min=0, a_max=None)
        box_h = np.clip(boxes[:, 3] - boxes[:, 1], a_min=0, a_max=None)
        full_width = np.isclose(box_w, float(w), atol=1e-3)
        full_height = np.isclose(box_h, float(h), atol=1e-3)
        full_span_mask = ~(full_width | full_height)

        if not np.any(full_span_mask):
            print(
                f"[YOLO] All detections rejected (full-width/height bbox) (ts={timestamp})"
            )
            return {
                'bbox': None,
                'confidence': 0.0,
                'observations': []
            }

        boxes = boxes[full_span_mask]
        confidences = confidences[full_span_mask]

        self.stats['yolo_detections'] += 1

        best_idx = int(np.argmax(confidences))
        best_box = boxes[best_idx]
        best_confidence = float(confidences[best_idx])

        print(
            f"[YOLO] Detected '{target_label}' n={len(boxes)} max_conf={best_confidence:.3f} "
            f"bbox={best_box.astype(int).tolist()} (ts={timestamp})"
        )

        result = {
            'bbox': best_box,
            'confidence': best_confidence,
            'observations': []
        }

        if obj_center_selector is not None:
            observations = obj_center_selector.compute_observations(
                bbox=best_box,
                confidence=best_confidence,
                rgb_image=rgb_image,
                depth_image=depth_image,
                pose=pose,
                timestamp=timestamp,
                class_id=0,
                target_label=target_label,
                debug=False
            )
            result['observations'] = observations

        return result

    def print_statistics(self):
        """打印统计信息"""
        print("\n" + "=" * 60)
        print("SemanticDetector Statistics")
        print("=" * 60)

    def _load_model(self):
        if self.detector_type in {"yolo_world", "yolo", "yoloworld"}:
            self._load_yolo_model()
            return

        print(f"Loading GroundingDINO model on {self.device}...")
        self.model = Model(
            model_config_path=self.model_config_path,
            model_checkpoint_path=self.model_checkpoint_path,
            device=self.device.type
        )
        print(f"GroundingDINO model loaded successfully on {self.device}!")

    def _load_yolo_model(self):
        from pathlib import Path

        ckpt = self.yolo_checkpoint or os.environ.get('OBJ_DET_YOLO_CHECKPOINT', '').strip()
        if not ckpt:
            raise ValueError(
                "YOLO checkpoint path missing; set 'yolo_checkpoint' (config/models) or OBJ_DET_YOLO_CHECKPOINT."
            )
        if not Path(ckpt).exists():
            raise FileNotFoundError(f"YOLO checkpoint not found: {ckpt}")

        from ultralytics import YOLO

        print(f"Loading YOLO model from {ckpt} on {self.device}...")
        self.model = YOLO(ckpt)
        if hasattr(self.model, "model") and self.model.model is not None:
            try:
                self.model.model.to(self.device)
            except Exception:
                pass
        self._yolo_last_classes = None
        print(f"YOLO model loaded successfully on {self.device}!")

    def _switch_device(self, target_device: str):
        if self.device.type == target_device:
            return
        self.device = torch.device(target_device)
        self._load_model()

    def _handle_cuda_oom(self, error) -> bool:
        if self.device.type != 'cuda' or not self.allow_cpu_fallback:
            return False
        print(
            "\n[SemanticDetector] CUDA Out Of Memory detected. "
            "Attempting to fall back to CPU for inference..."
        )
        try:
            torch.cuda.empty_cache()
        except Exception:
            pass
        self._switch_device('cpu')
        print(
            "[SemanticDetector] Switched to CPU mode. "
            "Inference will be slower, but processing continues.\n"
        )
        return True
        print(f"Frames processed:      {self.stats['frames_processed']}")
        print(f"DINO detections:       {self.stats['dino_detections']}")
        if self.stats['frames_processed'] > 0:
            print(f"Detection rate:        {100.0 * self.stats['dino_detections'] / self.stats['frames_processed']:.1f}%")
        print("=" * 60)

    def visualize_and_save(self, data_input, bbox, confidence, target_label, output_dir):
        """
        可视化检测结果并保存（仅绘制边界框）

        Args:
            data_input: DataInput 对象
            bbox: 边界框 [u_min, v_min, u_max, v_max]，如果为None则不保存
            confidence: 检测置信度
            target_label: 目标物体标签
            output_dir: 输出目录
        """
        if bbox is None:
            print(f"No visualization for timestamp {data_input.time_stamp} - no objects detected")
            return

        rgb_image = data_input.color
        timestamp = data_input.time_stamp

        # 转换RGB到BGR用于OpenCV保存
        image_bgr = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        result_image = image_bgr.copy()

        # 提取边界框坐标
        x1, y1, x2, y2 = bbox.astype(int)

        # 绘制边界框
        cv2.rectangle(result_image, (x1, y1), (x2, y2), (0, 255, 0), 2)

        # 绘制标签
        label = f"{target_label} {confidence:.2f}"
        cv2.putText(
            result_image,
            label,
            (x1, y1 - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            2,
        )

        # 保存结果
        os.makedirs(output_dir, exist_ok=True)
        
        # 使用更精确的文件名，避免覆盖
        # 使用 color_name（如果可用）或者高精度时间戳
        if hasattr(data_input, 'color_name') and data_input.color_name:
            frame_name = data_input.color_name
        else:
            # 使用高精度时间戳（保留3位小数）
            frame_name = f"frame_{timestamp:.3f}".replace('.', '_')
        
        output_path = os.path.join(output_dir, f"detected_{frame_name}.png")
        cv2.imwrite(output_path, result_image)
        print(f"Visualization saved to {output_path}")


def _demo():
    """
    简易测试：对单张图片运行椅子检测并输出可视化结果。
    """
    import sys
    import os
    
    # 添加当前目录到路径
    _THIS_DIR = os.path.dirname(os.path.abspath(__file__))
    if _THIS_DIR not in sys.path:
        sys.path.insert(0, _THIS_DIR)
    
    from mytypes import DataInput
    
    image_path = "/home/muye/catkin_ws/GSA_goal/catkin_ws/src/obj_det/test/frame-000323-color.png"
    target_label = "box"
    output_dir = os.path.join(os.path.dirname(image_path), "demo_outputs")

    if not os.path.exists(image_path):
        print(f"[Demo] Image not found: {image_path}")
        return

    detector = SemanticDetector(
        config={
            "groundingdino_config": "/home/muye/catkin_ws/GSA_goal/GroundingDINO/groundingdino/config/GroundingDINO_SwinT_OGC.py",
            "groundingdino_checkpoint": "/home/muye/catkin_ws/GSA_goal/models/groundingdino_swint_ogc.pth",
            "box_threshold": 0.60,
            "text_threshold": 0.30,
        }
    )

    image_bgr = cv2.imread(image_path, cv2.IMREAD_COLOR)
    if image_bgr is None:
        print(f"[Demo] Failed to load image: {image_path}")
        return
    rgb_image = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2RGB)

    depth_stub = np.zeros(rgb_image.shape[:2], dtype=np.float32)
    
    # 创建 DataInput 对象
    data_input = DataInput(
        idx=0,
        time_stamp=0.0,
        color=rgb_image,
        depth=depth_stub,
        color_name="frame-000000",
        intrinsics=np.eye(3),
        pose=np.eye(4)
    )
    
    result = detector.detect(
        data_input=data_input,
        target_label=target_label,
        obj_center_selector=None  # 不使用点云生成
    )

    detector.visualize_and_save(
        data_input=data_input,
        bbox=result["bbox"],
        confidence=result["confidence"],
        target_label=target_label,
        output_dir=output_dir,
    )


if __name__ == "__main__":
    _demo()
