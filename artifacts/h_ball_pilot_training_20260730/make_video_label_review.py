from __future__ import annotations

import csv
import json
from pathlib import Path

import cv2
import numpy as np


WORKSPACE = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = WORKSPACE / "artifacts" / "h_ball_pilot_training_20260730"
MANIFEST = (
    WORKSPACE
    / "competitions"
    / "2026_H_balance_ball"
    / "training"
    / "steel_ball_video"
    / "manifests"
    / "prelabel_review.csv"
)


def load_video_rows() -> list[dict[str, str]]:
    with MANIFEST.open("r", encoding="utf-8-sig", newline="") as handle:
        return [
            row
            for row in csv.DictReader(handle)
            if row["review_state"] == "needs_human_review"
        ]


def load_box(row: dict[str, str]) -> tuple[float, float, float, float] | None:
    label_path = Path(row["label"])
    text = label_path.read_text(encoding="utf-8").strip()
    if not text:
        return None
    parts = text.split()
    return tuple(float(value) for value in parts[1:5])


def render_tile(row: dict[str, str], width: int = 320, height: int = 180) -> np.ndarray:
    image = cv2.imread(row["image"])
    if image is None:
        raise RuntimeError(f"could not read {row['image']}")
    source_height, source_width = image.shape[:2]
    box = load_box(row)
    if box is not None:
        center_x, center_y, box_width, box_height = box
        x1 = int((center_x - box_width / 2) * source_width)
        y1 = int((center_y - box_height / 2) * source_height)
        x2 = int((center_x + box_width / 2) * source_width)
        y2 = int((center_y + box_height / 2) * source_height)
        color = (0, 255, 0) if float(row["max_confidence"]) >= 0.30 else (0, 165, 255)
        cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)

    image = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    cv2.rectangle(image, (0, 0), (width, 24), (0, 0, 0), -1)
    label = f"{Path(row['image']).stem} c={float(row['max_confidence']):.2f}"
    cv2.putText(
        image,
        label,
        (5, 17),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return image


def write_sheets(rows: list[dict[str, str]], split: str) -> list[str]:
    selected = [row for row in rows if row["split"] == split]
    outputs = []
    page_size = 25
    for page_start in range(0, len(selected), page_size):
        page = selected[page_start : page_start + page_size]
        sheet = np.full((5 * 180, 5 * 320, 3), 235, dtype=np.uint8)
        for index, row in enumerate(page):
            tile = render_tile(row)
            y, x = divmod(index, 5)
            sheet[y * 180 : (y + 1) * 180, x * 320 : (x + 1) * 320] = tile
        output = ARTIFACT_ROOT / f"review_{split}_{page_start // page_size + 1:02d}.jpg"
        cv2.imwrite(str(output), sheet, [cv2.IMWRITE_JPEG_QUALITY, 92])
        outputs.append(str(output))
    return outputs


def main() -> None:
    rows = load_video_rows()
    records = []
    for row in rows:
        box = load_box(row)
        record = {
            "split": row["split"],
            "image": row["image"],
            "confidence": float(row["max_confidence"]),
            "box": box,
        }
        records.append(record)

    valid = [record for record in records if record["box"] is not None]
    values = np.array([record["box"] for record in valid], dtype=float)
    suspicious = [
        record
        for record in valid
        if record["confidence"] < 0.30
        or not 0.20 <= record["box"][1] <= 0.58
        or not 0.008 <= record["box"][2] <= 0.080
        or not 0.015 <= record["box"][3] <= 0.120
    ]
    report = {
        "images": len(records),
        "empty_labels": len(records) - len(valid),
        "low_confidence_below_0_30": sum(
            record["confidence"] < 0.30 for record in valid
        ),
        "box_quantiles_cx_cy_w_h": {
            quantile: np.quantile(values, value, axis=0).tolist()
            for quantile, value in (
                ("minimum", 0.0),
                ("q10", 0.1),
                ("median", 0.5),
                ("q90", 0.9),
                ("maximum", 1.0),
            )
        },
        "suspicious": suspicious,
        "sheets": {
            "train": write_sheets(rows, "train"),
            "val": write_sheets(rows, "val"),
        },
    }
    output = ARTIFACT_ROOT / "video_label_review.json"
    output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(json.dumps({key: value for key, value in report.items() if key != "suspicious"}, indent=2))
    print("suspicious_count", len(suspicious))


if __name__ == "__main__":
    main()
