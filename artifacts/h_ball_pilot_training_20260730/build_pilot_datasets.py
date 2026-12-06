from __future__ import annotations

import shutil
from pathlib import Path

import cv2
import yaml


WORKSPACE = Path(__file__).resolve().parents[2]
ARTIFACT_ROOT = WORKSPACE / "artifacts" / "h_ball_pilot_training_20260730"
STATIC_ROOT = ARTIFACT_ROOT / "static_archive" / "data" / "dataset"
VIDEO_TRAIN = (
    WORKSPACE
    / "artifacts"
    / "h_ball_video_review_20260730"
    / "k230_095311_clean_640x360_25fps.mp4"
)
VIDEO_VAL = (
    WORKSPACE
    / "artifacts"
    / "h_ball_video_review_20260730"
    / "k230_095414_clean_640x360_25fps.mp4"
)
TEACHER_ROOT = ARTIFACT_ROOT / "dataset_teacher_static"
COMBINED_ROOT = ARTIFACT_ROOT / "dataset_combined"
SAMPLE_FPS = 3.0


def ensure_empty_dataset(root: Path) -> None:
    if root.exists() and any(root.rglob("*")):
        raise RuntimeError(f"dataset already contains files: {root}")
    for split in ("train", "val"):
        (root / "images" / split).mkdir(parents=True, exist_ok=True)
        (root / "labels" / split).mkdir(parents=True, exist_ok=True)


def copy_static_dataset() -> tuple[int, int]:
    images = sorted((STATIC_ROOT / "images").glob("*.jpg"))
    if len(images) != 200:
        raise RuntimeError(f"expected 200 labeled static images, found {len(images)}")

    teacher_train = 0
    teacher_val = 0
    for index, image_path in enumerate(images):
        label_path = STATIC_ROOT / "labels" / f"{image_path.stem}.txt"
        if not label_path.exists():
            raise FileNotFoundError(label_path)

        teacher_split = "val" if index % 10 == 9 else "train"
        teacher_name = f"static_{image_path.name}"
        teacher_label_name = f"static_{label_path.name}"
        shutil.copy2(image_path, TEACHER_ROOT / "images" / teacher_split / teacher_name)
        shutil.copy2(
            label_path,
            TEACHER_ROOT / "labels" / teacher_split / teacher_label_name,
        )
        if teacher_split == "train":
            teacher_train += 1
        else:
            teacher_val += 1

        shutil.copy2(image_path, COMBINED_ROOT / "images" / "train" / teacher_name)
        shutil.copy2(
            label_path,
            COMBINED_ROOT / "labels" / "train" / teacher_label_name,
        )
    return teacher_train, teacher_val


def extract_video(source: Path, split: str, prefix: str) -> int:
    capture = cv2.VideoCapture(str(source))
    if not capture.isOpened():
        raise RuntimeError(f"could not open video: {source}")
    source_fps = float(capture.get(cv2.CAP_PROP_FPS))
    if source_fps <= 0:
        raise RuntimeError(f"invalid video FPS: {source}")

    frame_interval = source_fps / SAMPLE_FPS
    next_sample = 0.0
    frame_index = 0
    saved = 0
    while True:
        ok, frame = capture.read()
        if not ok:
            break
        if frame_index + 1e-6 >= next_sample:
            output = (
                COMBINED_ROOT
                / "images"
                / split
                / f"{prefix}_{saved:06d}.jpg"
            )
            if not cv2.imwrite(
                str(output),
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, 95],
            ):
                raise RuntimeError(f"failed to write frame: {output}")
            saved += 1
            next_sample += frame_interval
        frame_index += 1
    capture.release()
    return saved


def write_yaml(root: Path, filename: str) -> Path:
    path = ARTIFACT_ROOT / filename
    payload = {
        "path": str(root.resolve()),
        "train": "images/train",
        "val": "images/val",
        "names": {0: "steel_ball"},
    }
    path.write_text(
        yaml.safe_dump(payload, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
    return path


def main() -> None:
    ensure_empty_dataset(TEACHER_ROOT)
    ensure_empty_dataset(COMBINED_ROOT)
    teacher_train, teacher_val = copy_static_dataset()
    video_train = extract_video(VIDEO_TRAIN, "train", "video_095311")
    video_val = extract_video(VIDEO_VAL, "val", "video_095414")
    teacher_yaml = write_yaml(TEACHER_ROOT, "teacher_static.yaml")
    combined_yaml = write_yaml(COMBINED_ROOT, "combined.yaml")
    print(
        {
            "teacher_train": teacher_train,
            "teacher_val": teacher_val,
            "combined_static_train": 200,
            "combined_video_train": video_train,
            "combined_video_val": video_val,
            "teacher_yaml": str(teacher_yaml),
            "combined_yaml": str(combined_yaml),
        }
    )


if __name__ == "__main__":
    main()
