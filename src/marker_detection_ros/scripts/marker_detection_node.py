#!/usr/bin/env python3

from collections import deque
import json
from dataclasses import dataclass, field
from pathlib import Path
from time import perf_counter
from typing import List, Optional, Tuple

import cv2
import cv_bridge
import numpy as np
import roslib.packages
import rospy
import torch
import torch.nn as nn
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO


KNOWN_CLASS_NAMES = ["S1", "S2", "S3", "S5", "S6", "S8", "S10"]
OTHER_CLASS_NAME = "others"
CNN_CLASS_NAMES = KNOWN_CLASS_NAMES + [OTHER_CLASS_NAME]
IMAGE_SIZE = 128
CNN_NORM_MEAN = [0.485, 0.456, 0.406]
CNN_NORM_STD = [0.229, 0.224, 0.225]


class SignpostCNN(nn.Module):
    def __init__(self, num_classes: int = len(CNN_CLASS_NAMES)):
        super().__init__()
        self.features = nn.Sequential(
            nn.Conv2d(3, 32, kernel_size=3, padding=1),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),
            nn.Conv2d(32, 64, kernel_size=3, padding=1),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),
            nn.Conv2d(64, 128, kernel_size=3, padding=1),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),
            nn.Conv2d(128, 128, kernel_size=3, padding=1),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.AdaptiveAvgPool2d(4),
        )
        self.classifier = nn.Sequential(
            nn.Flatten(),
            nn.Linear(128 * 4 * 4, 256),
            nn.ReLU(inplace=True),
            nn.Dropout(0.3),
            nn.Linear(256, num_classes),
        )

    def extract_features(self, x):
        return self.features(x).flatten(1)

    def forward(self, x):
        return self.classifier(self.features(x))


@dataclass
class NodeParams:
    image_topic: str = "/usb_cam/image_raw"
    yolo_weights: str = "models/yolo_best.pt"
    cnn_weights: str = "models/signpost_cnn_best.pth"
    yolo_conf: float = 0.7
    cls_threshold: float = 0.95
    imgsz: int = 640
    process_every_n_frames: int = 1
    log_every_n_frames: int = 300
    publish_overlay_image: bool = True
    device: str = "auto"
    half_precision: bool = True
    use_undistortion: bool = False
    require_two_circles_for_cnn: bool = True
    sign_target_width_m: float = 0.27
    sign_target_height_m: float = 0.31
    distance_estimation_mode: str = "average"
    camera_fx: float = 0.0
    camera_fy: float = 0.0
    camera_cx: float = 0.0
    camera_cy: float = 0.0
    camera_dist_coeffs: np.ndarray = field(
        default_factory=lambda: np.zeros(5, dtype=np.float64)
    )
    camera_to_imu_translation: np.ndarray = field(
        default_factory=lambda: np.zeros(3, dtype=np.float64)
    )
    camera_to_imu_rotation: np.ndarray = field(
        default_factory=lambda: np.eye(3, dtype=np.float64)
    )


@dataclass
class DetectionEstimate:
    marker_id: int
    class_name: str
    det_conf: float
    cls_score: float
    cls_metric: str
    bbox: Tuple[int, int, int, int]
    xyz_imu: Tuple[float, float, float]


@dataclass
class ClassificationResult:
    class_name: str
    score: float
    score_label: str


def build_device(device_arg: str) -> torch.device:
    if device_arg != "auto":
        return torch.device(device_arg)
    if torch.cuda.is_available():
        return torch.device("cuda")
    if hasattr(torch.backends, "mps") and torch.backends.mps.is_available():
        return torch.device("mps")
    return torch.device("cpu")


def package_path() -> Path:
    return Path(roslib.packages.get_pkg_dir("marker_detection_ros"))


def resolve_package_path(path_value: str) -> Path:
    candidate = Path(path_value)
    if candidate.is_absolute():
        return candidate
    return package_path() / candidate


def resolve_existing_package_path(path_value: str, label: str) -> Path:
    resolved = resolve_package_path(path_value)
    if not resolved.exists():
        raise RuntimeError(f"{label} not found: {resolved}")
    return resolved


def parse_numeric_array(value, expected_size: int) -> List[float]:
    if not isinstance(value, list) or len(value) != expected_size:
        raise ValueError(f"expected {expected_size}-element list")
    return [float(x) for x in value]


def serialize_results(detections: List[DetectionEstimate]) -> str:
    payload = {
        "detections": [
            {
                "id": det.marker_id,
                "x": det.xyz_imu[0],
                "y": det.xyz_imu[1],
                "z": det.xyz_imu[2],
            }
            for det in detections
        ]
    }
    return json.dumps(payload, separators=(",", ":"))


def load_camera_to_imu() -> Tuple[np.ndarray, np.ndarray]:
    translation = np.zeros(3, dtype=np.float64)
    rotation = np.eye(3, dtype=np.float64)
    config = rospy.get_param("~camera_to_imu", None)
    if not isinstance(config, dict):
        return translation, rotation

    try:
        translation[:] = parse_numeric_array(config.get("translation_m", []), 3)
        rotation_rows = config.get("rotation_matrix", [])
        if not isinstance(rotation_rows, list) or len(rotation_rows) != 3:
            raise ValueError("rotation_matrix must be 3x3")
        rotation = np.array(
            [parse_numeric_array(row, 3) for row in rotation_rows],
            dtype=np.float64,
        )
    except Exception as exc:
        rospy.logwarn("Invalid camera_to_imu config, using identity extrinsics: %s", exc)
        translation = np.zeros(3, dtype=np.float64)
        rotation = np.eye(3, dtype=np.float64)

    return translation, rotation


def load_camera_intrinsics(params: NodeParams) -> None:
    config = rospy.get_param("~camera_intrinsics", None)
    if not isinstance(config, dict):
        raise RuntimeError("camera_intrinsics must be configured for 3D output.")

    try:
        params.camera_fx = float(config["fx"])
        params.camera_fy = float(config["fy"])
        params.camera_cx = float(config["cx"])
        params.camera_cy = float(config["cy"])
        dist_coeffs = config.get("dist_coeffs", [0.0, 0.0, 0.0, 0.0, 0.0])
        if not isinstance(dist_coeffs, list) or len(dist_coeffs) not in (4, 5, 8):
            raise ValueError("dist_coeffs must be a 4, 5, or 8 element list")
        params.camera_dist_coeffs = np.array(
            [float(x) for x in dist_coeffs],
            dtype=np.float64,
        )
    except Exception as exc:
        raise RuntimeError(f"invalid camera_intrinsics: {exc}") from exc


def preprocess_for_cnn(crop_bgr: np.ndarray) -> Tuple[torch.Tensor, np.ndarray]:
    crop_rgb = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2RGB)
    resized = cv2.resize(crop_rgb, (IMAGE_SIZE, IMAGE_SIZE), interpolation=cv2.INTER_LINEAR)
    tensor = torch.from_numpy(resized.astype(np.float32) / 255.0).permute(2, 0, 1)
    return tensor.unsqueeze(0), resized


def has_two_circles(crop_bgr: np.ndarray) -> bool:
    height, width = crop_bgr.shape[:2]
    if height < 12 or width < 12:
        return False

    gray = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2GRAY)
    target_min_side = 48
    scale = max(1.0, target_min_side / float(min(height, width)))
    if scale > 1.0:
        gray = cv2.resize(
            gray,
            (max(1, int(width * scale)), max(1, int(height * scale))),
            interpolation=cv2.INTER_LINEAR,
        )

    # Improve local contrast in dim crops before edge-based circle detection.
    gray = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    min_dim = min(gray.shape[:2])
    circles = cv2.HoughCircles(
        gray,
        cv2.HOUGH_GRADIENT,
        dp=1.2,
        minDist=max(6, int(min_dim * 0.18)),
        param1=80,
        param2=7,
        minRadius=max(2, int(min_dim * 0.06)),
        maxRadius=max(4, int(min_dim * 0.30)),
    )
    if circles is None:
        return False
    return circles.shape[1] >= 2


def classify_crop(
    crop_bgr: np.ndarray,
    model: SignpostCNN,
    threshold: float,
    norm_mean: torch.Tensor,
    norm_std: torch.Tensor,
) -> Tuple[ClassificationResult, np.ndarray]:
    tensor, preview = preprocess_for_cnn(crop_bgr)
    tensor = tensor.to(device=norm_mean.device, dtype=norm_mean.dtype)
    tensor = (tensor - norm_mean) / norm_std

    with torch.inference_mode():
        logits = model(tensor)
        probs = torch.softmax(logits, dim=1)
        conf, pred = probs.max(dim=1)

    pred_idx = int(pred.item())
    if pred_idx >= len(CNN_CLASS_NAMES):
        rospy.logwarn(f"CNN output index {pred_idx} out of range (num classes={len(CNN_CLASS_NAMES)})")
        return ClassificationResult(class_name="unknown", score=0.0, score_label="cls"), preview
    cls_name = CNN_CLASS_NAMES[pred_idx]
    confidence = float(conf.item())
    if cls_name == OTHER_CLASS_NAME or confidence < threshold:
        return ClassificationResult(
            class_name="unknown",
            score=confidence,
            score_label="cls",
        ), preview
    return ClassificationResult(
        class_name=cls_name,
        score=confidence,
        score_label="cls",
    ), preview


def sign_id_from_name(name: str) -> int:
    if not name.startswith("S"):
        return -1
    try:
        return int(name[1:])
    except ValueError:
        return -1


def estimate_depth(
    x1: int,
    y1: int,
    x2: int,
    y2: int,
    params: NodeParams,
) -> float:
    center_u = 0.5 * (x1 + x2)
    center_v = 0.5 * (y1 + y2)
    left_x, _ = pixel_to_normalized(float(x1), center_v, params)
    right_x, _ = pixel_to_normalized(float(x2), center_v, params)
    _, top_y = pixel_to_normalized(center_u, float(y1), params)
    _, bottom_y = pixel_to_normalized(center_u, float(y2), params)

    bbox_width_norm = abs(right_x - left_x)
    bbox_height_norm = abs(bottom_y - top_y)
    width_est = (
        params.sign_target_width_m / bbox_width_norm
        if bbox_width_norm > 1e-9 and params.sign_target_width_m > 0.0
        else None
    )
    height_est = (
        params.sign_target_height_m / bbox_height_norm
        if bbox_height_norm > 1e-9 and params.sign_target_height_m > 0.0
        else None
    )

    mode = params.distance_estimation_mode.lower()
    if mode == "width":
        return width_est if width_est is not None else float("nan")
    if mode == "height":
        return height_est if height_est is not None else float("nan")
    valid = [e for e in (width_est, height_est) if e is not None]
    return float(sum(valid) / len(valid)) if valid else float("nan")


def validate_params(params: NodeParams) -> None:
    valid_modes = {"average", "width", "height"}
    if params.distance_estimation_mode.lower() not in valid_modes:
        raise RuntimeError(
            "distance_estimation_mode must be one of: average, width, height"
        )
    if params.camera_fx <= 0.0 or params.camera_fy <= 0.0:
        raise RuntimeError("camera_intrinsics fx/fy must be > 0")
    if params.sign_target_width_m <= 0.0 and params.sign_target_height_m <= 0.0:
        raise RuntimeError(
            "at least one of sign_target_width_m/sign_target_height_m must be > 0"
        )


def transform_camera_to_imu(camera_point: np.ndarray, params: NodeParams) -> np.ndarray:
    return params.camera_to_imu_rotation @ camera_point + params.camera_to_imu_translation


def pixel_to_normalized(
    u: float,
    v: float,
    params: NodeParams,
) -> Tuple[float, float]:
    if not params.use_undistortion:
        return (
            (u - params.camera_cx) / params.camera_fx,
            (v - params.camera_cy) / params.camera_fy,
        )

    camera_matrix = np.array(
        [
            [params.camera_fx, 0.0, params.camera_cx],
            [0.0, params.camera_fy, params.camera_cy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    points = np.array([[[u, v]]], dtype=np.float64)
    undistorted = cv2.undistortPoints(
        points,
        camera_matrix,
        params.camera_dist_coeffs,
    )
    return float(undistorted[0, 0, 0]), float(undistorted[0, 0, 1])


def draw_label(image: np.ndarray, text: str, origin: Tuple[int, int], color: Tuple[int, int, int]) -> None:
    x, y = origin
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.65
    thickness = 1
    (text_w, text_h), baseline = cv2.getTextSize(text, font, font_scale, thickness)
    top = max(0, y - text_h - baseline - 6)
    bottom = max(text_h + baseline + 6, y)
    right = min(image.shape[1], x + text_w + 8)
    cv2.rectangle(image, (x, top), (right, bottom), (0, 0, 0), -1)
    cv2.putText(
        image,
        text,
        (x + 4, bottom - baseline - 3),
        font,
        font_scale,
        color,
        thickness,
        cv2.LINE_AA,
    )


def is_complete_bbox(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    image_width: int,
    image_height: int,
) -> bool:
    edge_margin_px = 3.0
    return (
        x1 >= edge_margin_px
        and y1 >= edge_margin_px
        and x2 <= float(image_width) - edge_margin_px
        and y2 <= float(image_height) - edge_margin_px
    )


class MarkerDetectionNode:
    def __init__(self):
        self.params = NodeParams()
        self.bridge = cv_bridge.CvBridge()
        self.frame_count = 0
        self.processing_times_ms = deque(maxlen=300)
        self.processed_frame_timestamps_s = deque(maxlen=60)
        self._load_params()
        validate_params(self.params)

        self.device = build_device(self.params.device)
        self.use_half = self.params.half_precision and self.device.type == "cuda"
        if self.device.type == "cuda":
            torch.backends.cudnn.benchmark = True

        self.yolo_weights_path = resolve_existing_package_path(
            self.params.yolo_weights, "YOLO weights"
        )
        self.cnn_weights_path = resolve_existing_package_path(
            self.params.cnn_weights, "CNN weights"
        )

        self.yolo_model = YOLO(str(self.yolo_weights_path))
        self.cnn_model = SignpostCNN(num_classes=len(CNN_CLASS_NAMES))
        state_dict = torch.load(
            str(self.cnn_weights_path),
            map_location=self.device,
        )
        self.cnn_model.load_state_dict(state_dict)
        self.cnn_model.to(self.device)
        if self.use_half:
            self.cnn_model.half()
        self.cnn_model.eval()
        norm_dtype = torch.float16 if self.use_half else torch.float32
        self.cnn_norm_mean = torch.tensor(
            CNN_NORM_MEAN, dtype=norm_dtype, device=self.device
        ).view(1, 3, 1, 1)
        self.cnn_norm_std = torch.tensor(
            CNN_NORM_STD, dtype=norm_dtype, device=self.device
        ).view(1, 3, 1, 1)

        self.detections_pub = rospy.Publisher("marker_detection/detections", String, queue_size=1)
        self.image_pub = None
        self.cnn_image_pub = None
        if self.params.publish_overlay_image:
            self.image_pub = rospy.Publisher("marker_detection/image", Image, queue_size=1)
            self.cnn_image_pub = rospy.Publisher("marker_detection/cnn_input", Image, queue_size=1)

        self.image_sub = rospy.Subscriber(
            self.params.image_topic,
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=2 ** 24,
        )

        rospy.loginfo("marker_detection_ros node ready")
        rospy.loginfo("image_topic: %s", self.params.image_topic)
        rospy.loginfo("yolo_weights: %s", self.yolo_weights_path)
        rospy.loginfo("cnn_weights: %s", self.cnn_weights_path)
        rospy.loginfo("device: %s", self.device)
        rospy.loginfo("half_precision: %s", self.use_half)
        rospy.loginfo("use_undistortion: %s", self.params.use_undistortion)
        rospy.loginfo(
            "require_two_circles_for_cnn: %s",
            self.params.require_two_circles_for_cnn,
        )
        rospy.loginfo(
            "yolo_conf: %.2f, cls_threshold: %.2f, imgsz: %d",
            self.params.yolo_conf,
            self.params.cls_threshold,
            self.params.imgsz,
        )
        rospy.loginfo(
            "cnn_classification: 8-class softmax, others/low-confidence => unknown, threshold=%.2f",
            self.params.cls_threshold,
        )
        rospy.loginfo(
            "sign_target_width_m: %.3f, sign_target_height_m: %.3f, distance_estimation_mode: %s",
            self.params.sign_target_width_m,
            self.params.sign_target_height_m,
            self.params.distance_estimation_mode,
        )
        has_distortion = bool(np.any(np.abs(self.params.camera_dist_coeffs) > 1e-12))
        distortion_status = self.params.use_undistortion and has_distortion
        rospy.loginfo("distortion_correction: %s", "enabled" if distortion_status else "disabled")

    def _load_params(self) -> None:
        p = self.params
        p.image_topic = rospy.get_param("~image_topic", p.image_topic)
        p.yolo_weights = rospy.get_param("~yolo_weights", p.yolo_weights)
        p.cnn_weights = rospy.get_param("~cnn_weights", p.cnn_weights)
        p.yolo_conf = float(rospy.get_param("~yolo_conf", p.yolo_conf))
        p.cls_threshold = float(rospy.get_param("~cls_threshold", p.cls_threshold))
        p.imgsz = int(rospy.get_param("~imgsz", p.imgsz))
        p.process_every_n_frames = max(1, int(rospy.get_param("~process_every_n_frames", p.process_every_n_frames)))
        p.log_every_n_frames = max(1, int(rospy.get_param("~log_every_n_frames", p.log_every_n_frames)))
        p.publish_overlay_image = bool(rospy.get_param("~publish_overlay_image", p.publish_overlay_image))
        p.device = str(rospy.get_param("~device", p.device))
        p.half_precision = bool(rospy.get_param("~half_precision", p.half_precision))
        p.use_undistortion = bool(rospy.get_param("~use_undistortion", p.use_undistortion))
        p.require_two_circles_for_cnn = bool(
            rospy.get_param("~require_two_circles_for_cnn", p.require_two_circles_for_cnn)
        )
        p.sign_target_width_m = float(rospy.get_param("~sign_target_width_m", p.sign_target_width_m))
        p.sign_target_height_m = float(rospy.get_param("~sign_target_height_m", p.sign_target_height_m))
        p.distance_estimation_mode = str(
            rospy.get_param("~distance_estimation_mode", p.distance_estimation_mode)
        )
        load_camera_intrinsics(p)
        p.camera_to_imu_translation, p.camera_to_imu_rotation = load_camera_to_imu()

    def image_callback(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except cv_bridge.CvBridgeError as exc:
            rospy.logwarn_throttle(2.0, "cv_bridge conversion failed: %s", exc)
            return

        if frame is None or frame.size == 0:
            return

        self.frame_count += 1
        if ((self.frame_count - 1) % self.params.process_every_n_frames) != 0:
            return

        start_time = perf_counter()
        detections, overlay, cnn_preview = self.process_frame(frame)
        end_time = perf_counter()
        elapsed_ms = (end_time - start_time) * 1000.0
        self.processing_times_ms.append(elapsed_ms)
        self.processed_frame_timestamps_s.append(end_time)

        if self.frame_count % self.params.log_every_n_frames == 0 and self.processing_times_ms:
            avg_ms = sum(self.processing_times_ms) / len(self.processing_times_ms)
            rospy.loginfo(
                "processed %d frames, last=%.1f ms, avg(<=%d)=%.1f ms, detections=%d",
                self.frame_count,
                elapsed_ms,
                len(self.processing_times_ms),
                avg_ms,
                len(detections),
            )

        if detections:
            self.detections_pub.publish(String(data=serialize_results(detections)))

        if self.image_pub is not None and self.image_pub.get_num_connections() > 0 and overlay is not None:
            fps = self.compute_overlay_fps()
            if fps is not None:
                draw_label(overlay, f"FPS {fps:.1f}", (8, 28), (255, 255, 0))
            try:
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(overlay, encoding="bgr8"))
            except cv_bridge.CvBridgeError as exc:
                rospy.logwarn_throttle(2.0, "overlay publish failed: %s", exc)

        if (
            self.cnn_image_pub is not None
            and self.cnn_image_pub.get_num_connections() > 0
            and cnn_preview is not None
        ):
            try:
                self.cnn_image_pub.publish(self.bridge.cv2_to_imgmsg(cnn_preview, encoding="bgr8"))
            except cv_bridge.CvBridgeError as exc:
                rospy.logwarn_throttle(2.0, "cnn input preview publish failed: %s", exc)

    def compute_overlay_fps(self) -> Optional[float]:
        if len(self.processed_frame_timestamps_s) < 2:
            return None

        duration_s = (
            self.processed_frame_timestamps_s[-1] - self.processed_frame_timestamps_s[0]
        )
        if duration_s <= 1e-6:
            return None

        return (len(self.processed_frame_timestamps_s) - 1) / duration_s

    def process_frame(
        self, frame: np.ndarray
    ) -> Tuple[List[DetectionEstimate], Optional[np.ndarray], Optional[np.ndarray]]:
        results = self.yolo_model.predict(
            source=frame,
            conf=self.params.yolo_conf,
            imgsz=self.params.imgsz,
            verbose=False,
            device=str(self.device),
            half=self.use_half,
        )
        overlay = frame.copy() if self.params.publish_overlay_image else None
        if not results or results[0].boxes is None:
            return [], overlay, None
        boxes = results[0].boxes
        cnn_preview = None
        cnn_preview_score = float("-inf")
        detections: List[DetectionEstimate] = []

        frame_height, frame_width = frame.shape[:2]
        for box in boxes:
            if box.xyxy is None or len(box.xyxy) == 0:
                continue
            raw_x1, raw_y1, raw_x2, raw_y2 = box.xyxy[0].tolist()
            if not is_complete_bbox(
                raw_x1,
                raw_y1,
                raw_x2,
                raw_y2,
                frame_width,
                frame_height,
            ):
                continue

            x1, y1, x2, y2 = raw_x1, raw_y1, raw_x2, raw_y2
            x1 = max(0, int(x1))
            y1 = max(0, int(y1))
            x2 = min(frame_width, int(x2))
            y2 = min(frame_height, int(y2))
            if x2 <= x1 or y2 <= y1:
                continue

            crop = frame[y1:y2, x1:x2]
            if crop.size == 0:
                continue

            det_conf = float(box.conf[0].item()) if box.conf is not None else 0.0
            color = (0, 255, 0)
            cls_name = "unknown"
            cls_score = 0.0
            cls_metric = "cls"
            label = f"unknown | yolo {det_conf:.2f}"
            distance_m: Optional[float] = None

            if self.params.require_two_circles_for_cnn and not has_two_circles(crop):
                color = (0, 165, 255)
                label = f"rejected(no 2 circles) | yolo {det_conf:.2f}"
            else:
                cls_result, cnn_input = classify_crop(
                    crop,
                    self.cnn_model,
                    self.params.cls_threshold,
                    self.cnn_norm_mean,
                    self.cnn_norm_std,
                )
                if det_conf > cnn_preview_score:
                    cnn_preview_score = det_conf
                    cnn_preview = cv2.cvtColor(cnn_input, cv2.COLOR_RGB2BGR)
                    cnn_preview = cv2.resize(cnn_preview, (256, 256), interpolation=cv2.INTER_NEAREST)
                    draw_label(
                        cnn_preview,
                        "CNN input",
                        (8, 28),
                        (0, 255, 255),
                    )
                cls_name = cls_result.class_name
                cls_score = cls_result.score
                cls_metric = cls_result.score_label
                label = f"{cls_name} | yolo {det_conf:.2f} | {cls_metric} {cls_score:.2f}"

            if cls_name == "unknown":
                color = (0, 165, 255)
            else:
                center_u = 0.5 * (x1 + x2)
                center_v = 0.5 * (y1 + y2)
                depth = estimate_depth(x1, y1, x2, y2, self.params)
                if np.isfinite(depth) and depth > 0.0:
                    norm_x, norm_y = pixel_to_normalized(
                        center_u,
                        center_v,
                        self.params,
                    )
                    camera_point = np.array(
                        [
                            norm_x * depth,
                            norm_y * depth,
                            depth,
                        ],
                        dtype=np.float64,
                    )
                    distance_m = float(np.linalg.norm(camera_point))
                    imu_point = transform_camera_to_imu(camera_point, self.params)
                    marker_id = sign_id_from_name(cls_name)
                    if marker_id >= 0:
                        detections.append(
                            DetectionEstimate(
                                marker_id=marker_id,
                                class_name=cls_name,
                                det_conf=det_conf,
                                cls_score=cls_score,
                                cls_metric=cls_metric,
                                bbox=(x1, y1, x2, y2),
                                xyz_imu=(
                                    float(imu_point[0]),
                                    float(imu_point[1]),
                                    float(imu_point[2]),
                                ),
                            )
                        )
                    else:
                        color = (0, 165, 255)
                        rospy.logwarn_throttle(2.0, "invalid class name for publish: %s", cls_name)
                else:
                    color = (0, 165, 255)
                    rospy.logwarn_throttle(2.0, "depth estimate invalid, skipping publish for %s", cls_name)

            if overlay is not None:
                if distance_m is not None and np.isfinite(distance_m):
                    label = f"{label} | {distance_m:.2f}m"
                cv2.rectangle(overlay, (x1, y1), (x2, y2), color, 2)
                draw_label(overlay, label, (x1, max(24, y1)), color)

        return detections, overlay, cnn_preview


def main():
    rospy.init_node("marker_detection_node")
    node = MarkerDetectionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
