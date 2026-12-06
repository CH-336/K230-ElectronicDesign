from __future__ import annotations

from pathlib import Path

from ultralytics import YOLO


WORKSPACE = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = WORKSPACE / "artifacts" / "h_ball_pilot_training_20260730"
VIDEO_ROOT = WORKSPACE / "artifacts" / "h_ball_video_review_20260730"
MODEL_PATH = (
    ARTIFACT_ROOT
    / "runs"
    / "pilot_combined_yolo11n_320_v1"
    / "weights"
    / "best.pt"
)
VIDEOS = [
    VIDEO_ROOT / "k230_095311_clean_640x360_25fps.mp4",
    VIDEO_ROOT / "k230_095414_clean_640x360_25fps.mp4",
]


def main() -> None:
    model = YOLO(str(MODEL_PATH))
    for index, video_path in enumerate(VIDEOS, start=1):
        model.predict(
            source=str(video_path),
            imgsz=320,
            conf=0.25,
            iou=0.45,
            device=0,
            save=True,
            project=str((ARTIFACT_ROOT / "predictions").resolve()),
            name=f"video_{index}",
            exist_ok=True,
            line_width=2,
            verbose=False,
        )
        print(f"rendered: {video_path}")


if __name__ == "__main__":
    main()
