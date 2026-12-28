#!/usr/bin/env python3
"""Realtime detector + BoT-SORT + ONNX/QNN ReID target tracker."""
from collections import deque
from pathlib import Path
import sys
import time

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
ROOT = THIS_DIR.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

try:
    from .target_identity import Candidate, TargetIdentity, box_iou
except ImportError:
    from target_identity import Candidate, TargetIdentity, box_iou


def candidates_from(tracks, features):
    candidates = []
    for row, feat in zip(tracks, features):
        if not np.isfinite(feat).all() or np.linalg.norm(feat) < 1e-6:
            continue
        w, h = row[2:4] - row[:2]
        overlap = max(
            (box_iou(row[:4], other[:4]) for other in tracks if other[4] != row[4]),
            default=0.0,
        )
        clean = w >= 32 and h >= 80 and overlap < 0.30
        candidates.append(Candidate(int(row[4]), row[:4].copy(), float(row[5]), feat, bool(clean)))
    return candidates


def choose_target(candidates, point=None, track_id=None):
    available = [c for c in candidates if c.confidence >= 0.50 and c.clean]
    if point is not None:
        x, y = point
        inside = [c for c in available if c.box[0] <= x <= c.box[2] and c.box[1] <= y <= c.box[3]]
        return min(inside, key=lambda c: np.prod(c.box[2:] - c.box[:2]), default=None)
    if track_id is not None:
        return next((c for c in available if c.track_id == track_id), None)
    return max(available, key=lambda c: np.prod(c.box[2:] - c.box[:2]), default=None)


def allow_newer_onnxruntime():
    """BoxMOT 16 pins ORT 1.18.1; newer ORT works and keeps NumPy 2 compatible."""
    try:
        from importlib.metadata import version
        from packaging.version import Version
        from boxmot.utils.checks import RequirementsChecker
    except Exception:
        return

    original = RequirementsChecker.check_packages

    def patched(self, requirements, extra_args=None, cmds=None):
        filtered = []
        for req in requirements:
            text = str(req)
            if text == "onnxruntime-gpu==1.18.1":
                try:
                    if Version(version("onnxruntime-gpu")) >= Version("1.18.1"):
                        continue
                except Exception:
                    pass
            if text == "onnxruntime==1.18.1":
                try:
                    if Version(version("onnxruntime")) >= Version("1.18.1"):
                        continue
                except Exception:
                    pass
            filtered.append(req)
        if filtered:
            return original(self, filtered, extra_args=extra_args, cmds=cmds)
        return None

    RequirementsChecker.check_packages = patched


def rank_detections(dets, last_box=None, max_count=0):
    if max_count <= 0 or len(dets) <= max_count:
        return dets
    boxes = dets[:, :4]
    areas = np.maximum(boxes[:, 2] - boxes[:, 0], 0) * np.maximum(boxes[:, 3] - boxes[:, 1], 0)
    scores = dets[:, 4].copy() + 0.000001 * areas
    if last_box is not None:
        ious = np.asarray([box_iou(box, last_box) for box in boxes], dtype=np.float32)
        scores += 2.0 * ious
    keep = np.argsort(scores)[-max_count:]
    keep.sort()
    return dets[keep]


def letterbox_for_yolo(frame, imgsz, color=(114, 114, 114)):
    """Letterbox an OpenCV BGR frame using Ultralytics-compatible geometry."""
    height, width = frame.shape[:2]
    ratio = min(float(imgsz) / height, float(imgsz) / width)
    resized_w, resized_h = round(width * ratio), round(height * ratio)
    if (resized_w, resized_h) != (width, height):
        frame = cv2.resize(frame, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)
    pad_w, pad_h = imgsz - resized_w, imgsz - resized_h
    left, right = round(pad_w / 2 - 0.1), round(pad_w / 2 + 0.1)
    top, bottom = round(pad_h / 2 - 0.1), round(pad_h / 2 + 0.1)
    frame = cv2.copyMakeBorder(frame, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return frame, ratio, left, top


def prepare_qnn_detector_input(frame, imgsz, buffer=None):
    """Convert a BGR camera frame into a contiguous float32 NHWC YOLO input.

    The QNN backend consumes NHWC, so building that layout directly avoids a
    full NCHW->NHWC materialisation per frame. Pass ``buffer`` (shape
    ``(1, imgsz, imgsz, 3)``, float32) to reuse storage across frames: a fresh
    ~4.9 MB allocation every frame is a large slice of the CPU cost.
    """
    boxed, ratio, pad_x, pad_y = letterbox_for_yolo(frame, imgsz)
    rgb = cv2.cvtColor(boxed, cv2.COLOR_BGR2RGB)
    expected = (1, int(imgsz), int(imgsz), 3)
    if buffer is None or buffer.shape != expected or buffer.dtype != np.float32:
        buffer = np.empty(expected, dtype=np.float32)
    # In-place, same float32 rounding as the previous `astype(...)/255.0` path.
    np.divide(rgb, np.float32(255.0), out=buffer[0])
    return buffer, ratio, pad_x, pad_y


def nms_xyxy(boxes, scores, iou_threshold):
    """Greedy NMS for person-only YOLO outputs, with a vectorised inner loop.

    The previous version called ``box_iou`` once per pair *in Python*, i.e. O(n^2)
    interpreter work. A busy scene yields hundreds of low-confidence person boxes
    at conf=0.10, and that dominated the whole frame time.
    """
    if len(boxes) == 0:
        return np.empty(0, dtype=np.int32)
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(x2 - x1, 0.0) * np.maximum(y2 - y1, 0.0)
    order = np.argsort(scores)[::-1]
    keep = []
    while order.size:
        index = order[0]
        keep.append(index)
        if order.size == 1:
            break
        rest = order[1:]
        inter_w = np.minimum(x2[index], x2[rest]) - np.maximum(x1[index], x1[rest])
        inter_h = np.minimum(y2[index], y2[rest]) - np.maximum(y1[index], y1[rest])
        inter = np.clip(inter_w, 0.0, None) * np.clip(inter_h, 0.0, None)
        iou = inter / np.maximum(areas[index] + areas[rest] - inter, 1e-6)
        order = rest[iou < iou_threshold]
    return np.asarray(keep, dtype=np.int32)


def decode_qnn_yolov8_person_output(output, frame_shape, ratio, pad_x, pad_y,
                                    confidence_threshold=0.10, iou_threshold=0.65,
                                    max_candidates=300):
    """Decode raw YOLOv8 ``[1, 84, 8400]`` output into original-frame boxes."""
    prediction = np.asarray(output, dtype=np.float32)
    if prediction.ndim == 3:
        prediction = prediction[0]
    if prediction.ndim != 2:
        raise ValueError(f"QNN detector output must be rank 2/3, got {prediction.shape}")
    if prediction.shape[0] == 84:
        prediction = prediction.T
    if prediction.shape[1] < 5:
        raise ValueError(f"QNN detector output must contain xywh and class scores, got {prediction.shape}")

    # COCO class 0 is person. YOLOv8 ONNX output is [cx, cy, w, h, cls0, ...].
    scores = prediction[:, 4]
    selected = scores >= confidence_threshold
    prediction, scores = prediction[selected], scores[selected]
    if not len(prediction):
        return np.empty((0, 6), dtype=np.float32)
    # Keep only the strongest candidates: NMS is still O(n^2) in the number of
    # survivors, and conf=0.10 on a busy frame can leave thousands of boxes.
    if len(prediction) > max_candidates:
        top = np.argpartition(scores, -max_candidates)[-max_candidates:]
        prediction, scores = prediction[top], scores[top]

    boxes = prediction[:, :4].copy()
    boxes[:, 0] -= boxes[:, 2] / 2
    boxes[:, 1] -= boxes[:, 3] / 2
    boxes[:, 2] += boxes[:, 0]
    boxes[:, 3] += boxes[:, 1]
    boxes[:, [0, 2]] = (boxes[:, [0, 2]] - pad_x) / ratio
    boxes[:, [1, 3]] = (boxes[:, [1, 3]] - pad_y) / ratio
    height, width = frame_shape[:2]
    boxes[:, [0, 2]] = np.clip(boxes[:, [0, 2]], 0, width - 1)
    boxes[:, [1, 3]] = np.clip(boxes[:, [1, 3]], 0, height - 1)
    valid = (boxes[:, 2] > boxes[:, 0]) & (boxes[:, 3] > boxes[:, 1])
    boxes, scores = boxes[valid], scores[valid]
    if not len(boxes):
        return np.empty((0, 6), dtype=np.float32)
    keep = nms_xyxy(boxes, scores, iou_threshold)
    classes = np.zeros((len(keep), 1), dtype=np.float32)
    return np.concatenate((boxes[keep], scores[keep, None], classes), axis=1).astype(np.float32)


def prepare_qnn_reid_input(xyxys, frame, batch_size, buffer=None):
    """Crop BGR detections into a fixed-batch NHWC OSNet input ``[B,256,128,3]``.

    Pass ``buffer`` to reuse storage across frames. Slots that are not filled
    this frame are explicitly zeroed, because the QNN model runs a fixed batch
    and must not see stale crops.
    """
    real_count = min(len(xyxys), batch_size)
    expected = (int(batch_size), 256, 128, 3)
    if buffer is None or buffer.shape != expected or buffer.dtype != np.float32:
        buffer = np.zeros(expected, dtype=np.float32)
    mean = np.asarray([0.485, 0.456, 0.406], dtype=np.float32)
    std = np.asarray([0.229, 0.224, 0.225], dtype=np.float32)
    height, width = frame.shape[:2]
    filled = set()
    for index, box in enumerate(xyxys[:real_count]):
        x1, y1, x2, y2 = box.round().astype(int)
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(width, x2), min(height, y2)
        if x2 <= x1 or y2 <= y1:
            continue
        crop = cv2.resize(frame[y1:y2, x1:x2], (128, 256), interpolation=cv2.INTER_LINEAR)
        crop = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
        crop = crop.astype(np.float32) / 255.0
        buffer[index] = (crop - mean) / std
        filled.add(index)
    for index in range(batch_size):
        if index not in filled:
            buffer[index] = 0.0
    return buffer, real_count


def run_qnn_model(backend, input_tensor):
    """Invoke the user-owned QNN backend without putting business logic there."""
    if callable(backend):
        output = backend(input_tensor)
    else:
        # The current QNNReIDBackend has __call__ nested inside __init__. Keep that
        # file untouched and support it by using its already-created interpreter.
        interpreter = getattr(backend, "interpreter", None)
        if interpreter is None:
            raise RuntimeError("QNN backend did not create an interpreter")
        interpreter.set_input_tensor(0, input_tensor.transpose(0, 2, 3, 1).astype(np.float32))
        interpreter.invoke()
        output = interpreter.get_output_tensor(0)
    # aidlite hands back a read-only view onto the DSP buffer. Copy it so callers
    # can normalise in place (the QNN ReID path does `features /= norm`).
    return np.array(output, dtype=np.float32, copy=True)


def wrap_fixed_reid_batch(model, batch_size):
    if batch_size <= 0 or getattr(model, "_fixed_batch_wrapped", False):
        return
    original_get_features = model.get_features

    def fixed_get_features(xyxys, img):
        if xyxys.size == 0:
            return np.array([])
        real_count = min(len(xyxys), batch_size)
        xyxys_in = xyxys[:real_count]
        crops = model.get_crops(xyxys_in, img)
        crops = model.inference_preprocess(crops)
        if crops.shape[0] < batch_size:
            import torch

            pad_shape = (batch_size - crops.shape[0],) + tuple(crops.shape[1:])
            padding = torch.zeros(pad_shape, dtype=crops.dtype, device=crops.device)
            crops = torch.cat([crops, padding], dim=0)
        features = model.forward(crops)
        features = model.inference_postprocess(features)[:real_count]
        features = features / np.linalg.norm(features, axis=-1, keepdims=True)
        return features

    model.get_features = fixed_get_features
    model._dynamic_get_features = original_get_features
    model._fixed_batch_wrapped = True


class ONNXPersonTracker:
    """Online tracker returning one persistent target box for robot/video code.

    ``backend='onnx'`` runs both YOLO and ReID through ONNX Runtime.
    ``backend='qnn'`` runs both models through the QNN adapters.
    """

    def __init__(
        self,
        detector_model,
        reid_model,
        device="0",
        imgsz=640,
        fps=30.0,
        initial_select_seconds=2.0,
        reselect_after_lost_seconds=30.0,
        event_logs=False,
        point=None,
        target_track_id=None,
        reacquire_threshold=0.82,
        keep_threshold=0.45,
        margin=0.08,
        confirm_frames=8,
        track_buffer_seconds=3.0,
        reid_batch_size=0,
        backend="onnx",
        select_box_min_iou=0.10,
    ):
        import torch
        from boxmot import BotSort

        self.detector_path = Path(detector_model)
        self.reid_path = Path(reid_model)
        self.backend = str(backend).lower()
        self.reid_batch_size = int(reid_batch_size)
        if self.backend not in {"onnx", "qnn"}:
            raise ValueError("backend must be 'onnx' or 'qnn'")
        if self.backend == "onnx" and not self.detector_path.exists():
            raise FileNotFoundError(f"Missing YOLO ONNX model: {self.detector_path}")
        if self.backend == "onnx" and not self.reid_path.exists():
            raise FileNotFoundError(f"Missing ONNX ReID model: {self.reid_path}")
        if self.backend == "qnn" and not self.detector_path.exists():
            raise FileNotFoundError(f"Missing QNN detector model: {self.detector_path}")
        if self.backend == "qnn" and not self.reid_path.exists():
            raise FileNotFoundError(f"Missing QNN ReID model: {self.reid_path}")
        if self.backend == "qnn" and self.reid_batch_size <= 0:
            raise ValueError("QNN ReID requires a positive fixed reid_batch_size")
        if self.backend == "onnx":
            allow_newer_onnxruntime()

        cv2.setNumThreads(2)
        torch.set_num_threads(4)
        self.device = torch.device("cpu" if str(device) == "cpu" else f"cuda:{device}")
        self.device_arg = device
        self.half = False
        self.imgsz = imgsz
        self.initial_select_frames = max(1, round(float(initial_select_seconds) * fps))
        self.reselect_after_lost_seconds = float(reselect_after_lost_seconds)
        self.event_logs = bool(event_logs)
        if self.reselect_after_lost_seconds <= 0:
            raise ValueError("reselect_after_lost_seconds must be positive")
        self.point = point
        self.target_track_id = target_track_id
        self.frame_index = 0
        self.fps = float(fps)
        self._selection_track_id = None
        self._selection_count = 0
        self._target_centers = deque(maxlen=12)
        self._target_was_visible = False
        self._lost_direction = None
        self._loss_started_frame = None
        # Interactive selection: an operator-drawn box (tracked-image pixels)
        # that is matched against the next candidates. While it is pending the
        # "largest person" heuristic is suppressed, so the operator's choice
        # never races with the automatic enrolment.
        self.select_box_min_iou = float(select_box_min_iou)
        self._pending_box = None
        self._pending_box_deadline = None
        self._manual_selected_frame = None

        if self.backend == "onnx":
            from ultralytics import YOLO

            self.detector = YOLO(str(self.detector_path), task="detect")
        else:
            try:
                from .qnn_backends import QNNDetectorBackend
            except ImportError:
                from qnn_backends import QNNDetectorBackend

            self.detector = QNNDetectorBackend(str(self.detector_path))
        self.tracker = BotSort(
            reid_weights=self.reid_path,
            device=self.device,
            half=self.half,
            track_high_thresh=0.35,
            track_low_thresh=0.10,
            new_track_thresh=0.50,
            track_buffer=round(track_buffer_seconds * self.fps),
            frame_rate=round(self.fps),
            match_thresh=0.8,
            proximity_thresh=0.5,
            appearance_thresh=0.25,
            cmc_method="sof",
            # In QNN mode BoT-SORT receives embeddings explicitly from
            # QNNReIDBackend. Construct it without a BoxMOT ReID model so
            # no ONNX ReID model is loaded or run on that path.
            with_reid=self.backend == "onnx",
            fuse_first_associate=True,
        )
        if self.backend == "onnx":
            self.reid_model = self.tracker.model
            wrap_fixed_reid_batch(self.reid_model, self.reid_batch_size)
        else:
            try:
                from .qnn_backends import QNNReIDBackend
            except ImportError:
                from qnn_backends import QNNReIDBackend

            self.reid_model = QNNReIDBackend(str(self.reid_path))
            # update(..., embs=features) then uses these QNN features for
            # association. BoxMOT never accesses tracker.model in this path.
            self.tracker.with_reid = True
            self.tracker.model = None
        if self.backend == "onnx" and self.reid_batch_size <= 0:
            self.tracker.model.warmup()
        self._identity_settings = dict(
            fps=self.fps,
            reacquire_threshold=reacquire_threshold,
            keep_threshold=keep_threshold,
            margin=margin,
            confirm_frames=confirm_frames,
        )
        self.memory = TargetIdentity(**self._identity_settings)

    def _select_initial_largest(self, candidates):
        """Enroll the largest clean person only after uninterrupted visibility."""
        largest = choose_target(candidates)
        if largest is None:
            self._selection_track_id = None
            self._selection_count = 0
            return None
        if largest.track_id == self._selection_track_id:
            self._selection_count += 1
        else:
            self._selection_track_id = largest.track_id
            self._selection_count = 1
        if self._selection_count >= self.initial_select_frames:
            return largest
        return None

    def request_box(self, box, hold_seconds=5.0):
        """Queue an operator-drawn box (tracked-image pixels) as the target.

        The box is matched against the candidates of the next processed frame:
        the best IoU wins, with a falling back to the smallest candidate that
        contains the box centre (for a loosely drawn box). Automatic "largest
        person" enrolment is suppressed while a box is pending so the operator
        always wins, and the box expires after ``hold_seconds`` (0 = never).

        Returns the sanitised ``numpy`` box; raises ``ValueError`` if it is too
        small to contain a person.
        """
        x1, y1, x2, y2 = (float(v) for v in box)
        x1, x2 = min(x1, x2), max(x1, x2)
        y1, y2 = min(y1, y2), max(y1, y2)
        if x2 - x1 < 4.0 or y2 - y1 < 8.0:
            raise ValueError(
                f"selection box too small: {x2 - x1:.0f}x{y2 - y1:.0f} px")
        self._pending_box = np.array([x1, y1, x2, y2], dtype=np.float32)
        hold = max(0.0, float(hold_seconds))
        self._pending_box_deadline = (
            None if hold <= 0.0
            else self.frame_index + max(1, round(hold * self.fps)))
        # Restart the automatic streak: the next enrolment must be this box.
        self._selection_track_id = None
        self._selection_count = 0
        self._event_log(
            f"收到人工框选 [{x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f}] px")
        return self._pending_box

    def cancel_box(self):
        """Drop a pending operator selection, keeping the current target."""
        self._pending_box = None
        self._pending_box_deadline = None

    @property
    def pending_box(self):
        """Queued operator selection box (tracked-image pixels) or ``None``."""
        return None if self._pending_box is None else self._pending_box.tolist()

    def _match_box(self, candidates):
        """Best candidate for the pending box, or None if nothing fits yet."""
        box = self._pending_box
        if box is None or not candidates:
            return None
        best_iou, best = max(
            ((box_iou(box, candidate.box), candidate) for candidate in candidates),
            key=lambda item: item[0])
        if best_iou >= self.select_box_min_iou:
            return best
        # Loosely drawn box: the smallest person whose box contains its centre.
        cx = float((box[0] + box[2]) / 2.0)
        cy = float((box[1] + box[3]) / 2.0)
        inside = [candidate for candidate in candidates
                  if candidate.box[0] <= cx <= candidate.box[2]
                  and candidate.box[1] <= cy <= candidate.box[3]]
        return min(inside,
                   key=lambda candidate: np.prod(candidate.box[2:] - candidate.box[:2]),
                   default=None)

    def _lost_side(self, frame_width):
        """Return the side where the tracked person was moving when lost."""
        if not self._target_centers:
            return None
        first_x = self._target_centers[0]
        last_x = self._target_centers[-1]
        movement = last_x - first_x
        movement_threshold = max(12.0, frame_width * 0.02)
        if abs(movement) >= movement_threshold:
            return "RIGHT" if movement > 0 else "LEFT"
        return "RIGHT" if last_x >= frame_width / 2.0 else "LEFT"

    def _begin_reselection(self, lost_seconds):
        """Discard identity only after its configured continuous-loss timeout."""
        self._event_log("目标人物消失30s,取消目标锁定")
        self.memory.event(
            "reselect_timeout",
            self.frame_index,
            person_id=1,
            lost_seconds=round(lost_seconds, 3),
        )
        self.memory = TargetIdentity(**self._identity_settings)
        self._selection_track_id = None
        self._selection_count = 0
        self._target_centers.clear()
        self._target_was_visible = False
        self._lost_direction = None
        self._loss_started_frame = None

    def reset(self):
        """Forget the enrolled person without touching the event history.

        Called when tracking is disarmed, so that arming it again enrolls
        whoever is in front of the camera at that moment instead of trying to
        re-acquire the person that was being followed before.
        """
        self._event_log("停止跟踪，清除已锁定人物")
        self.memory = TargetIdentity(**self._identity_settings)
        self._selection_track_id = None
        self._selection_count = 0
        self._target_centers.clear()
        self._target_was_visible = False
        self._lost_direction = None
        self._loss_started_frame = None
        self._pending_box = None
        self._pending_box_deadline = None
        self._manual_selected_frame = None

    @staticmethod
    def _direction_text(direction):
        return {"LEFT": "左侧", "RIGHT": "右侧"}.get(direction, "未知")

    def _event_log(self, message):
        if self.event_logs:
            print(message, flush=True)

    def infer(self, frame):
        before = time.perf_counter()
        timing = dict.fromkeys((
            "detector_preprocess", "detector_npu", "detector_decode_nms",
            "detection_filter_rank", "reid_preprocess", "reid_npu",
            "reid_postprocess", "association",
        ), 0.0)
        if self.backend == "onnx":
            result = self.detector.predict(
                frame,
                classes=[0],
                conf=0.10,
                iou=0.65,
                imgsz=self.imgsz,
                device=self.device_arg,
                half=False,
                verbose=False,
            )[0]
            dets = result.boxes.data.cpu().numpy().astype(np.float32).reshape(-1, 6)
        else:
            stage = time.perf_counter()
            detector_input, ratio, pad_x, pad_y = prepare_qnn_detector_input(
                frame, self.imgsz, getattr(self, "_detector_buffer", None))
            self._detector_buffer = detector_input
            timing["detector_preprocess"] = (time.perf_counter() - stage) * 1000.0
            stage = time.perf_counter()
            detector_output = run_qnn_model(self.detector, detector_input)
            timing["detector_npu"] = (time.perf_counter() - stage) * 1000.0
            stage = time.perf_counter()
            dets = decode_qnn_yolov8_person_output(
                detector_output, frame.shape, ratio, pad_x, pad_y
            )
            timing["detector_decode_nms"] = (time.perf_counter() - stage) * 1000.0
        if len(dets):
            stage = time.perf_counter()
            good = (dets[:, 2] - dets[:, 0] >= 4) & (dets[:, 3] - dets[:, 1] >= 8)
            dets = dets[good]
            dets = rank_detections(dets, self.memory.last_box, self.reid_batch_size)
            timing["detection_filter_rank"] = (time.perf_counter() - stage) * 1000.0
        if not len(dets):
            features = np.empty((0, 512), np.float32)
        elif self.backend == "onnx":
            features = self.reid_model.get_features(dets[:, :4], frame).astype(np.float32)
        else:
            stage = time.perf_counter()
            reid_input, real_count = prepare_qnn_reid_input(
                dets[:, :4], frame, self.reid_batch_size,
                getattr(self, "_reid_buffer", None)
            )
            self._reid_buffer = reid_input
            timing["reid_preprocess"] = (time.perf_counter() - stage) * 1000.0
            stage = time.perf_counter()
            features = np.asarray(run_qnn_model(self.reid_model, reid_input), dtype=np.float32)
            timing["reid_npu"] = (time.perf_counter() - stage) * 1000.0
            stage = time.perf_counter()
            expected_shape = (self.reid_batch_size, 512)
            if features.shape != expected_shape:
                raise ValueError(f"QNN ReID output must be {expected_shape}, got {features.shape}")
            features = features[:real_count]
            features /= np.maximum(np.linalg.norm(features, axis=1, keepdims=True), 1e-12)
            timing["reid_postprocess"] = (time.perf_counter() - stage) * 1000.0
        stage = time.perf_counter()
        tracks = np.asarray(self.tracker.update(dets, frame, features), dtype=np.float32).reshape(-1, 8)
        embs = features[tracks[:, 7].astype(int)] if len(tracks) else np.empty((0, 512), np.float32)
        timing["association"] = (time.perf_counter() - stage) * 1000.0
        self._timing_ms = timing
        return tracks, embs, (time.perf_counter() - before) * 1000.0

    def update(self, frame):
        update_started = time.perf_counter()
        tracks, features, model_ms = self.infer(frame)
        selection_started = time.perf_counter()
        candidates = candidates_from(tracks, features)
        selected = None
        # Operator-drawn box first: it is the only way to pick somebody who is
        # not the largest person in view. Until it resolves (or expires) the
        # automatic enrolment below stays disabled.
        if self._pending_box is not None:
            chosen = self._match_box(candidates)
            if chosen is not None:
                self.memory.select(chosen, self.frame_index)
                self._manual_selected_frame = self.frame_index
                self._event_log("人工框选锁定人物")
                self._pending_box = None
                self._pending_box_deadline = None
                selected = chosen
            elif (self._pending_box_deadline is not None
                  and self.frame_index >= self._pending_box_deadline):
                self._pending_box = None
                self._pending_box_deadline = None
                self._event_log("人工框选超时：框内没有检测到可跟踪的人")
        if (self.memory.track_id is None and selected is None
                and self._pending_box is None):
            # Point/TID are retained for the robot node. Video analysis uses
            # the default branch: largest clean person stable for two seconds.
            if self.point is not None or self.target_track_id is not None:
                selected = choose_target(candidates, point=self.point, track_id=self.target_track_id)
            else:
                selected = self._select_initial_largest(candidates)
            if selected is not None:
                self.memory.select(selected, self.frame_index)
                self._event_log("人物已被锁定")
        result = self.memory.update(candidates, self.frame_index)
        target = result["target"]
        if target is not None:
            if self._loss_started_frame is not None:
                loss_duration = (self.frame_index - self._loss_started_frame) / self.fps
                self._event_log(
                    f"人物重新回到视野 | 人物消失持续时间: {loss_duration:.2f}s",
                )
                self._loss_started_frame = None
            if not self._target_was_visible:
                # A confirmed reappearance starts a fresh direction history.
                self._target_centers.clear()
            center_x = float((target.box[0] + target.box[2]) / 2.0)
            self._target_centers.append(center_x)
            self._target_was_visible = True
            self._lost_direction = None
        elif self._target_was_visible:
            self._lost_direction = self._lost_side(frame.shape[1])
            self._target_was_visible = False
            self._loss_started_frame = self.frame_index
            current_loss_seconds = max(
                0.0, (self.frame_index - self.memory.last_seen) / self.fps
            )
            self._event_log(
                "人物消失 | "
                f"方向: {self._direction_text(self._lost_direction)} | "
                f"人物消失持续时间: {current_loss_seconds:.2f}s",
            )
        if self.memory.last_seen is None or target is not None:
            lost_seconds = 0.0
        else:
            lost_seconds = max(0.0, (self.frame_index - self.memory.last_seen) / self.fps)
        reselect_started = False
        if (
            self.memory.track_id is not None
            and target is None
            and lost_seconds >= self.reselect_after_lost_seconds
        ):
            self._begin_reselection(lost_seconds)
            reselect_started = True
            result = dict(
                state="WAITING",
                target=None,
                candidate=None,
                scores={},
                similarity=None,
                pending_frames=0,
            )
            lost_seconds = 0.0
        self.frame_index += 1
        timing_ms = dict(self._timing_ms)
        timing_ms["target_selection"] = (time.perf_counter() - selection_started) * 1000.0
        timing_ms["tracker_update_total"] = (time.perf_counter() - update_started) * 1000.0
        return {
            "state": result["state"],
            "target": target,
            "target_box": target.box.tolist() if target is not None else None,
            "target_track_id": target.track_id if target is not None else None,
            "identity_track_id": self.memory.track_id,
            "similarity": result["similarity"],
            "pending_frames": result["pending_frames"],
            "lost_seconds": lost_seconds,
            "lost_direction": self._lost_direction,
            "reselect_started": reselect_started,
            "reselect_after_lost_seconds": self.reselect_after_lost_seconds,
            "selection_frames": self._selection_count,
            "selection_required_frames": self.initial_select_frames,
            "selection_track_id": self._selection_track_id,
            "candidates": candidates,
            "scores": result["scores"],
            "selected": selected is not None,
            "select_pending": self._pending_box is not None,
            "select_box": (self._pending_box.tolist()
                           if self._pending_box is not None else None),
            "manual_select_frames": (
                None if self._manual_selected_frame is None
                else self.frame_index - 1 - self._manual_selected_frame),
            "model_ms": model_ms,
            "timing_ms": timing_ms,
        }
