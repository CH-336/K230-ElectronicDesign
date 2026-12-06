from __future__ import annotations

import argparse
from pathlib import Path

import torch
import yaml
from ultralytics import YOLO


SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
DEFAULT_DATASET_ROOT = PROJECT_DIR / "dataset"
DEFAULT_RUNS_ROOT = PROJECT_DIR / "runs"


def count_images(directory: Path) -> int:
    if not directory.exists():
        return 0
    return sum(
        1
        for path in directory.iterdir()
        if path.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )


def write_runtime_yaml(dataset_root: Path) -> Path:
    payload = {
        "path": str(dataset_root.resolve()),
        "train": "images/train",
        "val": "images/val",
        "test": "images/test",
        "names": {0: "steel_ball"},
    }
    output = PROJECT_DIR / "data_runtime.yaml"
    output.write_text(
        yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description="Train the primary YOLO11n 320 model.")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--imgsz", type=int, default=320)
    parser.add_argument("--name", default="yolo11n_steel_ball_320")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument(
        "--model",
        type=Path,
        default=PROJECT_DIR / "weights" / "yolo11n.pt",
    )
    parser.add_argument("--project", type=Path, default=DEFAULT_RUNS_ROOT)
    parser.add_argument("--patience", type=int, default=25)
    parser.add_argument("--mosaic", type=float, default=0.25)
    parser.add_argument("--scale", type=float, default=0.20)
    parser.add_argument("--translate", type=float, default=0.05)
    args = parser.parse_args()

    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable; do not silently train on CPU")

    counts = {
        split: count_images(args.dataset_root / "images" / split)
        for split in ("train", "val", "test")
    }
    print("image_counts:", counts)
    if counts["train"] == 0 or counts["val"] == 0:
        raise RuntimeError("train and val must both contain images")

    data_yaml = write_runtime_yaml(args.dataset_root)
    if not args.model.exists():
        raise FileNotFoundError(f"initial model was not found: {args.model}")

    model = YOLO(str(args.model))
    model.train(
        data=str(data_yaml),
        imgsz=args.imgsz,
        epochs=args.epochs,
        batch=args.batch,
        device=0,
        workers=args.workers,
        amp=True,
        patience=args.patience,
        project=str(args.project.resolve()),
        name=args.name,
        exist_ok=False,
        seed=2026,
        deterministic=True,
        plots=True,
        mosaic=args.mosaic,
        scale=args.scale,
        translate=args.translate,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
