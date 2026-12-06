from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np
from ultralytics import YOLO


WORKSPACE = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = WORKSPACE / "artifacts" / "h_ball_pilot_training_20260730"
IMAGE_ROOT = ARTIFACT_ROOT / "dataset_combined" / "images" / "train"
MODEL_PATH = (
    ARTIFACT_ROOT
    / "runs"
    / "pilot_combined_yolo11n_320_v1"
    / "weights"
    / "best.pt"
)
HARD_NEGATIVE_INDICES = list(range(0, 8)) + [9] + list(range(12, 21))


def main() -> None:
    model = YOLO(str(MODEL_PATH))
    image_paths = [
        IMAGE_ROOT / f"video_095311_{index:06d}.jpg"
        for index in HARD_NEGATIVE_INDICES
    ]
    results = model.predict(
        source=[str(path) for path in image_paths],
        imgsz=320,
        conf=0.05,
        device=0,
        verbose=False,
    )

    records = []
    sheet = np.full((4 * 180, 5 * 320, 3), 235, dtype=np.uint8)
    for index, (image_path, result) in enumerate(zip(image_paths, results)):
        image = cv2.imread(str(image_path))
        detections = []
        if result.boxes is not None:
            for box in result.boxes:
                confidence = float(box.conf[0])
                x1, y1, x2, y2 = (int(round(float(value))) for value in box.xyxy[0])
                detections.append(
                    {
                        "confidence": confidence,
                        "xyxy": [x1, y1, x2, y2],
                    }
                )
                color = (0, 0, 255) if confidence >= 0.25 else (0, 165, 255)
                cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        records.append(
            {
                "image": str(image_path),
                "detections": detections,
            }
        )
        tile = cv2.resize(image, (320, 180), interpolation=cv2.INTER_AREA)
        cv2.rectangle(tile, (0, 0), (320, 24), (0, 0, 0), -1)
        max_confidence = max(
            (detection["confidence"] for detection in detections),
            default=0.0,
        )
        cv2.putText(
            tile,
            f"{image_path.stem} max={max_confidence:.2f}",
            (4, 17),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        row, column = divmod(index, 5)
        sheet[row * 180 : (row + 1) * 180, column * 320 : (column + 1) * 320] = tile

    output_image = ARTIFACT_ROOT / "hard_negative_predictions.jpg"
    cv2.imwrite(str(output_image), sheet, [cv2.IMWRITE_JPEG_QUALITY, 92])
    output_json = ARTIFACT_ROOT / "hard_negative_predictions.json"
    output_json.write_text(
        json.dumps(records, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(
        {
            "images": len(records),
            "detections_at_0_25": sum(
                any(
                    detection["confidence"] >= 0.25
                    for detection in record["detections"]
                )
                for record in records
            ),
            "detections_at_0_50": sum(
                any(
                    detection["confidence"] >= 0.50
                    for detection in record["detections"]
                )
                for record in records
            ),
            "review_sheet": str(output_image),
        }
    )


if __name__ == "__main__":
    main()
