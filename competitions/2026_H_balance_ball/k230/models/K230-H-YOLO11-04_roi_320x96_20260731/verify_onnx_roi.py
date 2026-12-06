"""Smoke-test the rectangular ONNX model on centre-cropped calibration images."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import onnxruntime as ort
from PIL import Image

from build_calibration_dataset import center_crop_to_model_aspect


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("onnx_path", type=Path)
    parser.add_argument("image_dir", type=Path)
    parser.add_argument("--threshold", type=float, default=0.40)
    args = parser.parse_args()

    session = ort.InferenceSession(
        str(args.onnx_path),
        providers=["CPUExecutionProvider"],
    )
    input_meta = session.get_inputs()[0]
    output_meta = session.get_outputs()[0]
    print("input:", input_meta.name, input_meta.shape, input_meta.type)
    print("output:", output_meta.name, output_meta.shape, output_meta.type)

    detected = 0
    image_paths = sorted(
        path
        for path in args.image_dir.iterdir()
        if path.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}
    )
    for image_path in image_paths:
        with Image.open(image_path) as image:
            roi = center_crop_to_model_aspect(image)
            tensor = np.asarray(roi, dtype=np.float32) / 255.0
            tensor = np.transpose(tensor, (2, 0, 1))[None, ...]
            tensor = np.ascontiguousarray(tensor)

        output = session.run(None, {input_meta.name: tensor})[0]
        max_score = float(np.max(output[0, 4:, :]))
        found = max_score >= args.threshold
        detected += int(found)
        print(
            f"{image_path.name}: max_score={max_score:.4f} "
            f"found={found}"
        )

    print(
        f"detected={detected}/{len(image_paths)} "
        f"at threshold={args.threshold:.2f}"
    )


if __name__ == "__main__":
    main()
