"""Resolve the default model files regardless of install layout.

Models live in ``<package_root>/models`` in the source tree and are installed to
``share/aid_person_follow/models``. Preferring the installed copy keeps the node
working after ``colcon build`` while the source-tree fallback keeps plain script
execution (``python -m aid_person_follow.…``) working too.
"""
from pathlib import Path

DETECTOR_QNN = "yolov8s_qcs8550_fp16.qnn236.ctx.bin.aidem"
REID_QNN = "osnet_x1_0_msmt17_b5_qcs8550_fp16.qnn236.ctx.bin.aidem"
DETECTOR_ONNX = "yolov8s.onnx"
REID_ONNX = "osnet_x1_0_msmt17_b5.onnx"


def models_dir() -> Path:
    """Return the directory that holds the model files."""
    try:
        from ament_index_python.packages import get_package_share_directory

        installed = Path(get_package_share_directory("aid_person_follow")) / "models"
        if installed.is_dir():
            return installed
    except Exception:
        pass
    # Source tree fallback: <root>/aid_person_follow/model_paths.py -> <root>/models
    return Path(__file__).resolve().parent.parent / "models"


def detector_model() -> str:
    return str(models_dir() / DETECTOR_QNN)


def reid_model() -> str:
    return str(models_dir() / REID_QNN)
