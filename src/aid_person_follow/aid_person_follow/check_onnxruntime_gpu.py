#!/usr/bin/env python3
"""Check whether ONNX Runtime can load CUDAExecutionProvider for local models."""
from pathlib import Path

import onnxruntime as ort


def main():
    print(f"onnxruntime: {ort.__version__}")
    print(f"available providers: {ort.get_available_providers()}")
    for path in [
        Path("aid_person_follow/models/yolov8s.onnx"),
        Path("aid_person_follow/models/osnet_x1_0_msmt17_b5.onnx"),
    ]:
        session = ort.InferenceSession(
            str(path),
            providers=["CUDAExecutionProvider", "CPUExecutionProvider"],
        )
        print(f"{path}: {session.get_providers()}")


if __name__ == "__main__":
    main()
