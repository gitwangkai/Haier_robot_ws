#!/usr/bin/env python3
"""QNN-only person tracker: YOLOv8 + OSNet ReID on the DSP, NumPy association.

This subclasses :class:`ONNXPersonTracker` to reuse its identity state machine
(target selection, loss/reacquire, reselect timeout) *without* inheriting its
dependency on PyTorch/BoxMOT: only ``__init__`` is replaced, and the inherited
``infer`` already has a QNN branch that runs the detector and ReID through
``qnn_backends`` and calls ``self.tracker.update(dets, frame, features)``.

:class:`SimpleTracker` implements that same ``update`` contract, so everything
downstream (``candidates_from``, ``TargetIdentity``) is reused unchanged.
"""
from collections import deque
from pathlib import Path

import cv2
import numpy as np

try:
    from .model_paths import detector_model as default_detector_model
    from .model_paths import reid_model as default_reid_model
    from .onnx_person_tracker import ONNXPersonTracker
    from .qnn_backends import QNNDetectorBackend, QNNReIDBackend
    from .simple_tracker import SimpleTracker
    from .target_identity import TargetIdentity
except ImportError:  # pragma: no cover - script style import fallback
    from model_paths import detector_model as default_detector_model
    from model_paths import reid_model as default_reid_model
    from onnx_person_tracker import ONNXPersonTracker
    from qnn_backends import QNNDetectorBackend, QNNReIDBackend
    from simple_tracker import SimpleTracker
    from target_identity import TargetIdentity


class QNNPersonTracker(ONNXPersonTracker):
    """Detector + ReID on QNN (aidlite/DSP) with a NumPy-only tracker."""

    def __init__(
        self,
        detector_model=None,
        reid_model=None,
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
        reid_batch_size=5,
        max_tracks=32,
        select_box_min_iou=0.10,
        tracker_options=None,
    ):
        # NOTE: intentionally does not call super().__init__(); that would import
        # torch/boxmot, which do not exist on the board. We initialise exactly
        # the state that the inherited update()/infer()/helpers rely on.
        self.detector_path = Path(detector_model or default_detector_model())
        self.reid_path = Path(reid_model or default_reid_model())
        self.backend = "qnn"
        self.reid_batch_size = int(reid_batch_size)
        if not self.detector_path.exists():
            raise FileNotFoundError(f"Missing QNN detector model: {self.detector_path}")
        if not self.reid_path.exists():
            raise FileNotFoundError(f"Missing QNN ReID model: {self.reid_path}")
        if self.reid_batch_size <= 0:
            raise ValueError("QNN ReID requires a positive fixed reid_batch_size")

        cv2.setNumThreads(2)

        self.imgsz = int(imgsz)
        self.fps = float(fps)
        self.initial_select_frames = max(1, round(float(initial_select_seconds) * self.fps))
        self.reselect_after_lost_seconds = float(reselect_after_lost_seconds)
        if self.reselect_after_lost_seconds <= 0:
            raise ValueError("reselect_after_lost_seconds must be positive")
        self.event_logs = bool(event_logs)

        # Placeholders kept for API parity with ONNXPersonTracker.
        self.device = None
        self.device_arg = "cpu"
        self.half = False

        self.point = point
        self.target_track_id = target_track_id
        self.frame_index = 0
        self._selection_track_id = None
        self._selection_count = 0
        self._target_centers = deque(maxlen=12)
        self._target_was_visible = False
        self._lost_direction = None
        self._loss_started_frame = None
        # Interactive selection state, mirroring ONNXPersonTracker.__init__.
        self.select_box_min_iou = float(select_box_min_iou)
        self._pending_box = None
        self._pending_box_deadline = None
        self._manual_selected_frame = None

        self.detector = QNNDetectorBackend(str(self.detector_path))
        self.reid_model = QNNReIDBackend(str(self.reid_path))
        tracker_kwargs = dict(
            max_lost=max(1, round(float(track_buffer_seconds) * self.fps)),
            max_tracks=int(max_tracks),
            track_high_thresh=0.35,
            track_low_thresh=0.10,
            new_track_thresh=0.50,
        )
        tracker_kwargs.update(tracker_options or {})
        self.tracker = SimpleTracker(**tracker_kwargs)

        self._identity_settings = dict(
            fps=self.fps,
            reacquire_threshold=reacquire_threshold,
            keep_threshold=keep_threshold,
            margin=margin,
            confirm_frames=confirm_frames,
        )
        self.memory = TargetIdentity(**self._identity_settings)

    def close(self):
        """Release DSP resources explicitly (aidlite frees them in __del__)."""
        self.detector = None
        self.reid_model = None
