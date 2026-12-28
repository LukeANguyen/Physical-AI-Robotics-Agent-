"""Export YOLOv8n weights to ONNX and print the Jetson TensorRT FP16 build command."""

from __future__ import annotations

import argparse
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser(description="Export YOLOv8n to ONNX for NVIDIA Jetson TensorRT")
    parser.add_argument("--weights", default="yolov8n.pt", help="Input PyTorch checkpoint path")
    parser.add_argument("--imgsz", type=int, default=320, help="Square export resolution")
    parser.add_argument("--output-dir", default="models", help="Directory for exported ONNX")
    args = parser.parse_args()

    try:
        from ultralytics import YOLO  # type: ignore[import-not-found]
    except ImportError as exc:
        raise SystemExit(
            "ultralytics is required for ONNX export. Install with: pip install -e '.[vision-yolo]'"
        ) from exc

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    model = YOLO(args.weights)
    exported = model.export(format="onnx", imgsz=args.imgsz, simplify=True, opset=17)
    onnx_path = Path(exported)
    engine_path = out_dir / f"{onnx_path.stem}_fp16.engine"
    print(f"Exported ONNX: {onnx_path}")
    print("Run on Jetson Orin to compile a TensorRT FP16 engine:")
    print(f"  /usr/src/tensorrt/bin/trtexec --onnx={onnx_path} --saveEngine={engine_path} --fp16")


if __name__ == "__main__":
    main()
