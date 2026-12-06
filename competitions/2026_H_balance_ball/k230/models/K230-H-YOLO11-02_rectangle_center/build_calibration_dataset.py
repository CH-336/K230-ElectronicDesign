"""Build nncase pytest-format calibration tensors from RGB images."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image


INPUT_SIZE = 320
LETTERBOX_VALUE = 114


def letterbox_rgb(image: Image.Image) -> Image.Image:
    image = image.convert("RGB")
    width, height = image.size
    scale = min(INPUT_SIZE / width, INPUT_SIZE / height)
    resized_width = max(1, round(width * scale))
    resized_height = max(1, round(height * scale))
    resized = image.resize(
        (resized_width, resized_height),
        Image.Resampling.BILINEAR,
    )

    canvas = Image.new(
        "RGB",
        (INPUT_SIZE, INPUT_SIZE),
        (LETTERBOX_VALUE, LETTERBOX_VALUE, LETTERBOX_VALUE),
    )
    left = (INPUT_SIZE - resized_width) // 2
    top = (INPUT_SIZE - resized_height) // 2
    canvas.paste(resized, (left, top))
    return canvas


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
    for sample_index, image_path in enumerate(image_paths):
        with Image.open(image_path) as image:
            rgb = letterbox_rgb(image)
            tensor = np.asarray(rgb, dtype=np.uint8)
            tensor = np.transpose(tensor, (2, 0, 1))[None, ...]
            tensor = np.ascontiguousarray(tensor)

        stem = args.output_dir / f"input_0_{sample_index}"
        tensor.tofile(stem.with_suffix(".bin"))
        stem.with_suffix(".txt").write_text(
            "# (1, 3, 320, 320)\n",
            encoding="ascii",
        )
        print(f"[{sample_index + 1:02d}/{len(image_paths):02d}] {image_path.name}")

    print(f"wrote {len(image_paths)} uint8 NCHW calibration samples")


if __name__ == "__main__":
    main()

