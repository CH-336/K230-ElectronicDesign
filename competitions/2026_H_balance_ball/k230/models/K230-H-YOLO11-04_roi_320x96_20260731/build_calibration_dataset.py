"""Build nncase calibration tensors for the 320x96 ROI model."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image


MODEL_WIDTH = 320
MODEL_HEIGHT = 96


def center_crop_to_model_aspect(image: Image.Image) -> Image.Image:
    image = image.convert("RGB")
    width, height = image.size
    target_ratio = MODEL_WIDTH / MODEL_HEIGHT
    source_ratio = width / height

    if source_ratio > target_ratio:
        crop_width = round(height * target_ratio)
        left = (width - crop_width) // 2
        crop = image.crop((left, 0, left + crop_width, height))
    else:
        crop_height = round(width / target_ratio)
        top = (height - crop_height) // 2
        crop = image.crop((0, top, width, top + crop_height))

    return crop.resize(
        (MODEL_WIDTH, MODEL_HEIGHT),
        Image.Resampling.BILINEAR,
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("image_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--limit", type=int, default=20)
    args = parser.parse_args()

    image_paths = sorted(
        path
        for path in args.image_dir.iterdir()
        if path.suffix.lower() in {".jpg", ".jpeg", ".png", ".bmp"}
    )
    if args.limit > 0:
        image_paths = image_paths[: args.limit]
    if not image_paths:
        raise RuntimeError("no calibration images found")

    args.output_dir.mkdir(parents=True, exist_ok=True)
    if any(args.output_dir.iterdir()):
        raise RuntimeError(
            f"calibration output is not empty: {args.output_dir}"
        )

    for sample_index, image_path in enumerate(image_paths):
        with Image.open(image_path) as image:
            roi = center_crop_to_model_aspect(image)
            tensor = np.asarray(roi, dtype=np.uint8)
            tensor = np.transpose(tensor, (2, 0, 1))[None, ...]
            tensor = np.ascontiguousarray(tensor)

        stem = args.output_dir / f"input_0_{sample_index}"
        tensor.tofile(stem.with_suffix(".bin"))
        stem.with_suffix(".txt").write_text(
            "# (1, 3, 96, 320)\n",
            encoding="ascii",
        )
        print(
            f"[{sample_index + 1:02d}/{len(image_paths):02d}] "
            f"{image_path.name}"
        )

    print(
        f"wrote {len(image_paths)} uint8 NCHW "
        f"{MODEL_WIDTH}x{MODEL_HEIGHT} calibration samples"
    )


if __name__ == "__main__":
    main()
