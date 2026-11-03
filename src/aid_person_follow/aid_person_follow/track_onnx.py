#!/usr/bin/env python3
"""Run video inference with ONNX or QNN detector/ReID + BoT-SORT."""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil
import subprocess
import time

import cv2

try:
    from .onnx_person_tracker import ONNXPersonTracker
except ImportError:
    from onnx_person_tracker import ONNXPersonTracker

THIS_DIR = Path(__file__).resolve().parent
ROOT = THIS_DIR.parent


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, default=ROOT / "camera_normal1.mp4")
    p.add_argument("--output", type=Path, default=THIS_DIR / "outputs/demo")
    p.add_argument("--backend", choices=("onnx", "qnn"), default="onnx",
                   help="Inference backend for both YOLO and ReID. Backends cannot be mixed.")
    p.add_argument("--detector_model", type=Path, default=THIS_DIR / "models/yolov8s.onnx",
                   help="YOLO model matching --backend: ONNX file or QNN artifact.")
    p.add_argument("--reid_model", type=Path, default=THIS_DIR / "models/osnet_x1_0_msmt17_b5.onnx",
                   help="OSNet model matching --backend: ONNX file or QNN artifact.")
    p.add_argument("--device", default="2", help="CUDA index in visible devices, or cpu")
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument(
        "--initial-select-seconds",
        type=float,
        default=2.0,
        help="At video start, enroll the largest person only after this continuous duration.",
    )
    p.add_argument(
        "--reselect-after-lost-seconds",
        type=float,
        default=30.0,
        help="Keep the original identity for this long after loss before selecting a new person.",
    )
    p.add_argument("--max-frames", type=int, default=0)
    p.add_argument("--show", action="store_true")
    p.add_argument(
        "--event-logs",
        action="store_true",
        help="Print lock/loss/reappearance/timeout events to stdout.",
    )
    p.add_argument("--reacquire-threshold", type=float, default=0.82)
    p.add_argument("--keep-threshold", type=float, default=0.45)
    p.add_argument("--margin", type=float, default=0.08)
    p.add_argument("--confirm-frames", type=int, default=8)
    p.add_argument("--track-buffer-seconds", type=float, default=3.0)
    p.add_argument("--reid-batch-size", type=int, default=5)
    args = p.parse_args()
    if args.backend == "qnn" and args.reid_batch_size <= 0:
        p.error("QNN ReID requires a positive --reid-batch-size (the current model uses 5)")
    if args.initial_select_seconds <= 0:
        p.error("--initial-select-seconds must be positive")
    if args.reselect_after_lost_seconds <= 0:
        p.error("--reselect-after-lost-seconds must be positive")
    return args


class VideoWriter:
    def __init__(self, path, width, height, fps):
        self.path = path
        self.process = None
        self.cv_writer = None
        if not shutil.which("ffmpeg"):
            # AidLux images commonly omit the ffmpeg executable. OpenCV's
            # mp4v writer keeps inference usable; it is less compressed than
            # the preferred H.264 route below.
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            self.cv_writer = cv2.VideoWriter(str(path), fourcc, fps, (width, height))
            if not self.cv_writer.isOpened():
                raise RuntimeError(
                    "Neither ffmpeg nor OpenCV MP4 (mp4v) video encoding is available"
                )
            print("ffmpeg not found; writing MP4 with OpenCV mp4v", flush=True)
            return
        self.partial = path.with_name(path.stem + ".partial.mp4")
        self.process = subprocess.Popen(
            [
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{width}x{height}",
                "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264",
                "-preset", "veryfast", "-crf", "20", "-threads", "2",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(self.partial),
            ],
            stdin=subprocess.PIPE,
        )

    def write(self, frame):
        if self.cv_writer is not None:
            self.cv_writer.write(frame)
        else:
            self.process.stdin.write(frame.tobytes())

    def close(self):
        if self.cv_writer is not None:
            self.cv_writer.release()
            return
        self.process.stdin.close()
        if self.process.wait() != 0:
            raise RuntimeError(f"Video encoding failed: {self.path}")
        self.partial.replace(self.path)


def draw(frame, result, fps_value, frame_idx, source_fps):
    for c in result["candidates"]:
        x1, y1, x2, y2 = [int(v) for v in c.box]
        is_target = result["target_track_id"] == c.track_id
        color = (80, 230, 70) if is_target else (170, 160, 140)
        score = result["scores"].get(c.track_id)
        score_text = "--" if score is None else f"{score:.3f}"
        label = (
            f"PERSON 1 | TID {c.track_id} | SIM {score_text}"
            if is_target else f"TID {c.track_id} | SIM {score_text}"
        )
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 3 if is_target else 1)
        cv2.putText(frame, label, (x1, max(20, y1 - 8)), 0, 0.55, color, 2)

    similarity = result["similarity"]
    similarity_text = "--" if similarity is None else f"{similarity:.3f}"
    identity_tid = result["identity_track_id"]
    identity_text = "--" if identity_tid is None else str(identity_tid)
    lines = [
        f"STATE: {result['state']} | FPS: {fps_value:.1f} | VIDEO: {frame_idx / source_fps:.1f}s",
        f"PERSON 1 TID: {identity_text} | ReID SIM: {similarity_text}",
    ]
    if result["state"] in {"LOST", "CONFIRMING"}:
        lines.append(f"LOST: {result['lost_seconds']:.2f}s")
        if result["lost_direction"] is not None:
            lines.append(f"EXIT DIRECTION: {result['lost_direction']}")
    if result["pending_frames"]:
        lines.append(f"REACQUIRE CONFIRM: {result['pending_frames']} frames")
    if result["state"] == "WAITING":
        lines.append(
            "SELECTING LARGEST: "
            f"{result['selection_frames']}/{result['selection_required_frames']} frames"
        )
    if result["reselect_started"]:
        lines.append(
            "OLD TARGET LOST "
            f"> {result['reselect_after_lost_seconds']:.0f}s: RESELECTING"
        )

    overlay_height = 10 + 28 * len(lines)
    cv2.rectangle(frame, (6, 6), (min(frame.shape[1] - 6, 570), overlay_height), (25, 25, 25), -1)
    for index, line in enumerate(lines):
        cv2.putText(frame, line, (12, 28 + 28 * index), 0, 0.62, (0, 255, 255), 2)
    return frame


def main():
    args = parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(str(args.source))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open video: {args.source}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    expected = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    limit = min(expected, args.max_frames) if args.max_frames else expected
    tracker = ONNXPersonTracker(
        detector_model=args.detector_model,
        reid_model=args.reid_model,
        device=args.device,
        imgsz=args.imgsz,
        fps=fps,
        initial_select_seconds=args.initial_select_seconds,
        reselect_after_lost_seconds=args.reselect_after_lost_seconds,
        event_logs=args.event_logs,
        reacquire_threshold=args.reacquire_threshold,
        keep_threshold=args.keep_threshold,
        margin=args.margin,
        confirm_frames=args.confirm_frames,
        track_buffer_seconds=args.track_buffer_seconds,
        reid_batch_size=args.reid_batch_size,
        backend=args.backend,
    )
    writer = VideoWriter(args.output / "annotated.mp4", width, height, fps)
    states = Counter()
    model_ms_total = 0.0
    start = time.perf_counter()
    processed = 0
    with (args.output / "frames.jsonl").open("w") as log:
        for idx in range(limit):
            ok, frame = cap.read()
            if not ok:
                break
            result = tracker.update(frame)
            model_ms_total += result["model_ms"]
            states[result["state"]] += 1
            current_fps = (idx + 1) / max(model_ms_total / 1000.0, 1e-6)
            log.write(json.dumps({
                "frame": idx,
                "time_s": round(idx / fps, 4),
                "state": result["state"],
                "target_track_id": result["target_track_id"],
                "target_box": result["target_box"],
                "similarity": result["similarity"],
                "lost_direction": result["lost_direction"],
                "reselect_started": result["reselect_started"],
            }) + "\n")
            writer.write(draw(frame, result, current_fps, idx, fps))
            processed = idx + 1
            if processed % 300 == 0:
                print(f"Progress {processed}/{limit} | {result['state']} | {current_fps:.1f} FPS", flush=True)
            if args.show:
                cv2.imshow("ONNX person following", frame)
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
    cap.release()
    writer.close()
    wall = time.perf_counter() - start
    summary = {
        "source": str(args.source.resolve()),
        "frames": processed,
        "duration_s": processed / fps,
        "state_frames": dict(states),
        "detector_reid_tracker_fps": processed / max(model_ms_total / 1000.0, 1e-6),
        "wall_seconds": wall,
        "export_fps": processed / max(wall, 1e-6),
        "settings": {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
    }
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    print(json.dumps(summary, indent=2, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
