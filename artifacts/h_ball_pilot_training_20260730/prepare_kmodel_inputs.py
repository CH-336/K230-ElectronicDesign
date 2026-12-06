from __future__ import annotations

import shutil
from pathlib import Path


WORKSPACE = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = WORKSPACE / "artifacts" / "h_ball_pilot_training_20260730"
WEIGHTS_ROOT = (
    ARTIFACT_ROOT
    / "runs"
    / "pilot_combined_yolo11n_320_v1"
    / "weights"
)
DATASET_ROOT = ARTIFACT_ROOT / "dataset_curated_v2" / "images" / "train"
MODEL_ROOT = (
    WORKSPACE
    / "competitions"
    / "2026_H_balance_ball"
    / "k230"
    / "models"
    / "K230-H-YOLO11-03_pilot_video_20260730"
)
CALIBRATION_IMAGES = MODEL_ROOT / "calibration_images"


def evenly_spaced(paths: list[Path], count: int) -> list[Path]:
    if len(paths) < count:
        raise RuntimeError(f"need {count} files, found {len(paths)}")
    if count == 1:
        return [paths[len(paths) // 2]]
    return [
        paths[round(index * (len(paths) - 1) / (count - 1))]
        for index in range(count)
    ]


def main() -> None:
    MODEL_ROOT.mkdir(parents=True, exist_ok=True)
    CALIBRATION_IMAGES.mkdir(parents=True, exist_ok=True)
    if any(CALIBRATION_IMAGES.iterdir()):
        raise RuntimeError(f"calibration image directory is not empty: {CALIBRATION_IMAGES}")

    shutil.copy2(
        WEIGHTS_ROOT / "best.pt",
        MODEL_ROOT / "steel_ball_yolo11n_pilot_v1_320.pt",
    )
    shutil.copy2(
        WEIGHTS_ROOT / "best.onnx",
        MODEL_ROOT / "steel_ball_yolo11n_pilot_v1_320.onnx",
    )

    static_images = sorted(DATASET_ROOT.glob("static_*.jpg"))
    video_images = sorted(DATASET_ROOT.glob("video_*.jpg"))
    selected_static = evenly_spaced(static_images, 10)
    selected_video = evenly_spaced(video_images, 10)
    for index in range(10):
        shutil.copy2(
            selected_static[index],
            CALIBRATION_IMAGES / f"cal_{index * 2:02d}_static.jpg",
        )
        shutil.copy2(
            selected_video[index],
            CALIBRATION_IMAGES / f"cal_{index * 2 + 1:02d}_video.jpg",
        )

    print(
        {
            "model_root": str(MODEL_ROOT),
            "static_calibration_images": len(selected_static),
            "video_calibration_images": len(selected_video),
        }
    )


if __name__ == "__main__":
    main()
