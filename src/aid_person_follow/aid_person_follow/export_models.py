#!/usr/bin/env python3
"""Export the current YOLOv8 and BoxMOT ReID weights into aid_person_follow/models."""
import argparse
from types import SimpleNamespace
import shutil
from pathlib import Path

THIS_DIR = Path(__file__).resolve().parent
ROOT = THIS_DIR.parent


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--yolo", type=Path, default=ROOT / "weights/yolov8s.pt")
    p.add_argument("--reid", type=Path, default=ROOT / "weights/osnet_x1_0_msmt17.pt")
    p.add_argument("--out", type=Path, default=THIS_DIR / "models")
    p.add_argument("--device", default="cpu", help="Device for ReID export. CPU is the safest default.")
    p.add_argument("--imgsz", type=int, default=640)
    p.add_argument("--reid-batch-size", type=int, default=5)
    p.add_argument("--force", action="store_true", help="Re-export even when target ONNX files exist.")
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    target_yolo = args.out / "yolov8s.onnx"
    if target_yolo.exists() and not args.force:
        print(f"YOLO ONNX exists: {target_yolo}", flush=True)
    else:
        from ultralytics import YOLO

        yolo_out = Path(YOLO(str(args.yolo)).export(format="onnx", imgsz=args.imgsz, opset=12, simplify=True))
        target_yolo.unlink(missing_ok=True)
        shutil.move(str(yolo_out), target_yolo)
        print(f"YOLO ONNX: {target_yolo}", flush=True)

    target_reid = args.out / f"osnet_x1_0_msmt17_b{args.reid_batch_size}.onnx"
    if target_reid.exists() and not args.force:
        print(f"ReID ONNX exists: {target_reid}", flush=True)
    else:
        import onnx
        import torch
        import onnxslim
        from boxmot.engine.export import setup_model

        export_args = SimpleNamespace(
            weights=args.reid,
            device=args.device,
            half=False,
            optimize=False,
            batch_size=args.reid_batch_size,
            imgsz=(256, 128),
        )
        model, dummy_input = setup_model(export_args)
        reid_out = args.reid.with_suffix(".onnx")
        torch.onnx.export(
            model,
            (dummy_input,),
            str(reid_out),
            opset_version=12,
            input_names=["images"],
            output_names=["output0"],
        )
        model_onnx = onnx.load(str(reid_out))
        onnx.checker.check_model(model_onnx)
        model_onnx = onnxslim.slim(model_onnx)
        if getattr(model_onnx, "ir_version", 0) > 10:
            model_onnx.ir_version = 10
        onnx.save(model_onnx, str(reid_out))
        target_reid.unlink(missing_ok=True)
        shutil.move(str(reid_out), target_reid)
        print(f"ReID ONNX: {target_reid}", flush=True)


if __name__ == "__main__":
    main()
