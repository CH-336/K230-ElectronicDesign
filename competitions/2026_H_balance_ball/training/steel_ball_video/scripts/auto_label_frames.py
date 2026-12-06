from __future__ import annotations

import argparse
import csv
from pathlib import Path

from ultralytics import YOLO


SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
DEFAULT_DATASET_ROOT = PROJECT_DIR / "dataset"


def xyxy_to_yolo(
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    image_width: int,
    image_height: int,
) -> tuple[float, float, float, float]:
    width = max(0.0, x2 - x1)
    height = max(0.0, y2 - y1)
    center_x = x1 + width / 2.0
    center_y = y1 + height / 2.0
    return (
        center_x / image_width,
        center_y / image_height,
        width / image_width,
        height / image_height,
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Generate review-only YOLO prelabels; human review remains mandatory."
    )
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--confidence", type=float, default=0.35)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()

    model = YOLO(str(args.model))
    review_rows: list[dict[str, str | int | float]] = []

    for split in ("train", "val", "test"):
        image_dir = args.dataset_root / "images" / split
        label_dir = args.dataset_root / "labels" / split
        label_dir.mkdir(parents=True, exist_ok=True)
        if not image_dir.exists():
            continue

        image_paths = sorted(
            path
            for path in image_dir.iterdir()
            if path.suffix.lower() in {".jpg", ".jpeg", ".png"}
        )
        for image_path in image_paths:
            label_path = label_dir / f"{image_path.stem}.txt"
            if label_path.exists() and not args.overwrite:
                review_rows.append(
                    {
                        "split": split,
                        "image": str(image_path.resolve()),
                        "label": str(label_path.resolve()),
                        "detections": -1,
                        "max_confidence": -1.0,
                        "review_state": "preserved_existing",
                    }
                )
                continue

            results = model.predict(
                source=str(image_path),
                imgsz=args.imgsz,
                conf=args.confidence,
                device=0,
                verbose=False,
            )
            result = results[0]
            lines: list[str] = []
            confidences: list[float] = []
            image_height, image_width = result.orig_shape
            if result.boxes is not None and len(result.boxes) > 0:
                # The physical scene contains at most one steel ball. Keep only
                # the highest-confidence proposal as a prelabel; a human must
                # still delete false positives on empty-pipe frames.
                best_box = max(result.boxes, key=lambda box: float(box.conf[0]))
                confidence = float(best_box.conf[0])
                x1, y1, x2, y2 = (
                    float(value) for value in best_box.xyxy[0]
                )
                if x2 > x1 and y2 > y1:
                    center_x, center_y, width, height = xyxy_to_yolo(
                        x1,
                        y1,
                        x2,
                        y2,
                        image_width,
                        image_height,
                    )
                    lines.append(
                        f"0 {center_x:.6f} {center_y:.6f} "
                        f"{width:.6f} {height:.6f}"
                    )
                    confidences.append(confidence)

            label_path.write_text(
                "\n".join(lines) + ("\n" if lines else ""),
                encoding="utf-8",
            )
            review_rows.append(
                {
                    "split": split,
                    "image": str(image_path.resolve()),
                    "label": str(label_path.resolve()),
                    "detections": len(lines),
                    "max_confidence": max(confidences) if confidences else 0.0,
                    "review_state": "needs_human_review",
                }
            )

    review_path = PROJECT_DIR / "manifests" / "prelabel_review.csv"
    fieldnames = [
        "split",
        "image",
        "label",
        "detections",
        "max_confidence",
        "review_state",
    ]
    with review_path.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(review_rows)
    print(f"review_manifest: {review_path}")
    print(f"images_seen: {len(review_rows)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
