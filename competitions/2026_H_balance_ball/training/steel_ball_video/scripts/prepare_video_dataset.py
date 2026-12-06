from __future__ import annotations

import argparse
import csv
import hashlib
import os
import shutil
import subprocess
from pathlib import Path


SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
DEFAULT_MANIFEST = PROJECT_DIR / "manifests" / "recording_manifest.csv"
DEFAULT_RAW_ROOT = PROJECT_DIR / "raw_videos"
DEFAULT_DATASET_ROOT = PROJECT_DIR / "dataset"
VALID_SPLITS = {"train", "val", "test"}


def find_ffmpeg() -> Path:
    command = shutil.which("ffmpeg")
    if command:
        return Path(command)

    local_app_data = os.environ.get("LOCALAPPDATA")
    if local_app_data:
        package_root = (
            Path(local_app_data)
            / "Microsoft"
            / "WinGet"
            / "Packages"
            / "Gyan.FFmpeg_Microsoft.Winget.Source_8wekyb3d8bbwe"
        )
        matches = sorted(package_root.glob("ffmpeg-*-full_build/bin/ffmpeg.exe"))
        if matches:
            return matches[-1]

    raise FileNotFoundError("ffmpeg was not found; reopen the terminal or install FFmpeg")


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_manifest(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        rows = list(csv.DictReader(handle))

    session_ids: set[str] = set()
    filenames: set[str] = set()
    selected: list[dict[str, str]] = []
    for line_number, row in enumerate(rows, start=2):
        if row.get("enabled", "1").strip() not in {"1", "true", "True", "yes"}:
            continue
        split = row["split"].strip()
        session_id = row["session_id"].strip()
        filename = row["filename"].strip()
        if split not in VALID_SPLITS:
            raise ValueError(f"line {line_number}: invalid split {split!r}")
        if not session_id or session_id in session_ids:
            raise ValueError(f"line {line_number}: duplicate/empty session_id {session_id!r}")
        if not filename or filename in filenames:
            raise ValueError(f"line {line_number}: duplicate/empty filename {filename!r}")
        fps = float(row["sample_fps"])
        if fps <= 0.0 or fps > 25.0:
            raise ValueError(f"line {line_number}: sample_fps must be in (0, 25]")
        session_ids.add(session_id)
        filenames.add(filename)
        selected.append(row)
    return selected


def extract_session(
    ffmpeg: Path,
    source: Path,
    output_dir: Path,
    session_id: str,
    sample_fps: float,
    overwrite: bool,
) -> list[Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    existing = sorted(output_dir.glob(f"{session_id}_*.jpg"))
    if existing and not overwrite:
        print(f"[skip] {session_id}: {len(existing)} frames already exist")
        return existing
    if overwrite:
        for path in existing:
            path.unlink()

    pattern = output_dir / f"{session_id}_%06d.jpg"
    command = [
        str(ffmpeg),
        "-hide_banner",
        "-loglevel",
        "error",
        "-i",
        str(source),
        "-vf",
        f"fps={sample_fps:g}",
        "-q:v",
        "2",
        str(pattern),
    ]
    subprocess.run(command, check=True)
    frames = sorted(output_dir.glob(f"{session_id}_*.jpg"))
    if not frames:
        raise RuntimeError(f"no frames were extracted from {source}")
    return frames


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Extract frames while preserving whole-video train/val/test splits."
    )
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--raw-root", type=Path, default=DEFAULT_RAW_ROOT)
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--overwrite", action="store_true")
    args = parser.parse_args()

    ffmpeg = find_ffmpeg()
    rows = load_manifest(args.manifest)
    frame_records: list[dict[str, str | int | float]] = []
    missing: list[Path] = []

    for row in rows:
        split = row["split"].strip()
        source = args.raw_root / split / row["filename"].strip()
        if not source.exists():
            missing.append(source)
            print(f"[missing] {source}")
            continue

        session_id = row["session_id"].strip()
        sample_fps = float(row["sample_fps"])
        output_dir = args.dataset_root / "images" / split
        frames = extract_session(
            ffmpeg,
            source,
            output_dir,
            session_id,
            sample_fps,
            args.overwrite,
        )
        source_hash = file_sha256(source)
        for frame_index, frame in enumerate(frames, start=1):
            frame_records.append(
                {
                    "split": split,
                    "session_id": session_id,
                    "source_video": str(source.resolve()),
                    "source_sha256": source_hash,
                    "sample_fps": sample_fps,
                    "frame_index": frame_index,
                    "image": str(frame.resolve()),
                }
            )
        print(f"[ok] {session_id}: {len(frames)} frames at {sample_fps:g} FPS")

    output_manifest = PROJECT_DIR / "manifests" / "frames_manifest.csv"
    output_manifest.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "split",
        "session_id",
        "source_video",
        "source_sha256",
        "sample_fps",
        "frame_index",
        "image",
    ]
    with output_manifest.open("w", encoding="utf-8-sig", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(frame_records)

    print(f"frames_manifest: {output_manifest}")
    print(f"total_frames: {len(frame_records)}")
    if missing:
        print(f"missing_videos: {len(missing)}")
    return 0 if frame_records else 2


if __name__ == "__main__":
    raise SystemExit(main())

