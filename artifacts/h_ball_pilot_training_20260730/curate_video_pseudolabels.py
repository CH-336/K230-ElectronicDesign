from __future__ import annotations

import csv
import json
import shutil
from pathlib import Path

import cv2
import numpy as np
import yaml


WORKSPACE = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = WORKSPACE / "artifacts" / "h_ball_pilot_training_20260730"
SOURCE_ROOT = ARTIFACT_ROOT / "dataset_combined"
OUTPUT_ROOT = ARTIFACT_ROOT / "dataset_curated_v2"
MANIFEST = (
    WORKSPACE
    / "competitions"
    / "2026_H_balance_ball"
    / "training"
    / "steel_ball_video"
    / "manifests"
    / "prelabel_review.csv"
)
MANUAL_REJECT = {
    "video_095311_000004.jpg",
    "video_095311_000006.jpg",
    "video_095311_000014.jpg",
    "video_095311_000019.jpg",
    "video_095311_000020.jpg",
}


def read_box(label_path: Path) -> tuple[float, float, float, float]:
    parts = label_path.read_text(encoding="utf-8").strip().split()
    if len(parts) != 5:
        raise ValueError(f"expected one YOLO box: {label_path}")
    return tuple(float(value) for value in parts[1:5])


def find_pipe_band(image: np.ndarray) -> tuple[int, int, int]:
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    height, width = image.shape[:2]
    white = (
        (hsv[:, :, 1] < 80)
        & (hsv[:, :, 2] > 145)
    ).astype(np.uint8)
    white[int(height * 0.65) :, :] = 0
    row_counts = white.sum(axis=1).astype(np.float32)
    smoothed = np.convolve(row_counts, np.ones(7, dtype=np.float32), mode="same")
    peak_y = int(np.argmax(smoothed))
    threshold = max(70.0, float(row_counts[peak_y]) * 0.28)

    top = peak_y
    while top > 0 and row_counts[top - 1] >= threshold:
        top -= 1
    bottom = peak_y
    while bottom + 1 < height and row_counts[bottom + 1] >= threshold:
        bottom += 1
    return top, bottom, peak_y


def local_contrast(
    gray: np.ndarray,
    box: tuple[float, float, float, float],
) -> float:
    height, width = gray.shape
    center_x, center_y, box_width, box_height = box
    cx = center_x * width
    cy = center_y * height
    half_w = max(3.0, box_width * width / 2.0)
    half_h = max(3.0, box_height * height / 2.0)
    yy, xx = np.ogrid[:height, :width]
    normalized = ((xx - cx) / half_w) ** 2 + ((yy - cy) / half_h) ** 2
    inner = normalized <= 0.70
    ring = (normalized >= 1.35) & (normalized <= 2.30)
    if not inner.any() or not ring.any():
        return -999.0
    return float(gray[ring].mean() - gray[inner].mean())


def render_review(
    records: list[dict],
    accepted: bool,
    filename: str,
) -> None:
    selected = [record for record in records if record["accepted"] == accepted]
    if not selected:
        return
    columns = 5
    tile_width, tile_height = 320, 180
    page_size = 25
    for page_start in range(0, len(selected), page_size):
        page = selected[page_start : page_start + page_size]
        sheet = np.full((5 * tile_height, columns * tile_width, 3), 235, dtype=np.uint8)
        for index, record in enumerate(page):
            image = cv2.imread(record["image"])
            source_height, source_width = image.shape[:2]
            center_x, center_y, box_width, box_height = record["box"]
            x1 = int((center_x - box_width / 2) * source_width)
            y1 = int((center_y - box_height / 2) * source_height)
            x2 = int((center_x + box_width / 2) * source_width)
            y2 = int((center_y + box_height / 2) * source_height)
            color = (0, 255, 0) if accepted else (0, 0, 255)
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
            top, bottom, _ = record["pipe_band"]
            cv2.line(image, (0, top), (source_width - 1, top), (255, 255, 0), 1)
            cv2.line(image, (0, bottom), (source_width - 1, bottom), (255, 255, 0), 1)
            tile = cv2.resize(
                image,
                (tile_width, tile_height),
                interpolation=cv2.INTER_AREA,
            )
            cv2.rectangle(tile, (0, 0), (tile_width, 24), (0, 0, 0), -1)
            text = (
                f"{Path(record['image']).stem} "
                f"c={record['confidence']:.2f} d={record['contrast']:.1f}"
            )
            cv2.putText(
                tile,
                text,
                (4, 17),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (255, 255, 255),
                1,
                cv2.LINE_AA,
            )
            row, column = divmod(index, columns)
            sheet[
                row * tile_height : (row + 1) * tile_height,
                column * tile_width : (column + 1) * tile_width,
            ] = tile
        output = ARTIFACT_ROOT / f"{filename}_{page_start // page_size + 1:02d}.jpg"
        cv2.imwrite(str(output), sheet, [cv2.IMWRITE_JPEG_QUALITY, 92])


def main() -> None:
    if OUTPUT_ROOT.exists() and any(OUTPUT_ROOT.rglob("*")):
        raise RuntimeError(f"output dataset already contains files: {OUTPUT_ROOT}")
    for split in ("train", "val"):
        (OUTPUT_ROOT / "images" / split).mkdir(parents=True, exist_ok=True)
        (OUTPUT_ROOT / "labels" / split).mkdir(parents=True, exist_ok=True)

    # All 200 original human labels remain in train.
    for image_path in sorted((SOURCE_ROOT / "images" / "train").glob("static_*.jpg")):
        label_path = SOURCE_ROOT / "labels" / "train" / f"{image_path.stem}.txt"
        shutil.copy2(image_path, OUTPUT_ROOT / "images" / "train" / image_path.name)
        shutil.copy2(label_path, OUTPUT_ROOT / "labels" / "train" / label_path.name)

    with MANIFEST.open("r", encoding="utf-8-sig", newline="") as handle:
        rows = [
            row
            for row in csv.DictReader(handle)
            if row["review_state"] == "needs_human_review"
        ]

    records = []
    for row in rows:
        image_path = Path(row["image"])
        label_path = Path(row["label"])
        image = cv2.imread(str(image_path))
        if image is None:
            raise RuntimeError(f"could not read {image_path}")
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        box = read_box(label_path)
        top, bottom, peak = find_pipe_band(image)
        center_y_pixels = box[1] * image.shape[0]
        vertical_margin = max(6, int((bottom - top + 1) * 0.25))
        on_pipe = top - vertical_margin <= center_y_pixels <= bottom + vertical_margin
        contrast = local_contrast(gray, box)
        confidence = float(row["max_confidence"])
        plausible_size = 0.015 <= box[2] <= 0.060 and 0.035 <= box[3] <= 0.100
        accepted = (
            confidence >= 0.18
            and on_pipe
            and contrast >= 8.0
            and plausible_size
            and image_path.name not in MANUAL_REJECT
        )
        record = {
            "split": row["split"],
            "image": str(image_path),
            "label": str(label_path),
            "confidence": confidence,
            "box": box,
            "pipe_band": (top, bottom, peak),
            "center_y_pixels": center_y_pixels,
            "contrast": contrast,
            "on_pipe": on_pipe,
            "plausible_size": plausible_size,
            "accepted": accepted,
        }
        records.append(record)
        if accepted:
            split = row["split"]
            shutil.copy2(image_path, OUTPUT_ROOT / "images" / split / image_path.name)
            shutil.copy2(label_path, OUTPUT_ROOT / "labels" / split / label_path.name)

    render_review(records, True, "curated_accepted")
    render_review(records, False, "curated_rejected")
    report_path = ARTIFACT_ROOT / "curation_report.json"
    report_path.write_text(
        json.dumps(records, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    yaml_path = ARTIFACT_ROOT / "curated.yaml"
    yaml_path.write_text(
        yaml.safe_dump(
            {
                "path": str(OUTPUT_ROOT.resolve()),
                "train": "images/train",
                "val": "images/val",
                "names": {0: "steel_ball"},
            },
            allow_unicode=True,
            sort_keys=False,
        ),
        encoding="utf-8",
    )
    for split in ("train", "val"):
        split_records = [record for record in records if record["split"] == split]
        print(
            split,
            "accepted",
            sum(record["accepted"] for record in split_records),
            "rejected",
            sum(not record["accepted"] for record in split_records),
        )
    print("curated_dataset", OUTPUT_ROOT)


if __name__ == "__main__":
    main()
