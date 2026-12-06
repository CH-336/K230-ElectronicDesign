from __future__ import annotations

import sys

import cv2
import torch
import ultralytics

from prepare_video_dataset import find_ffmpeg


def main() -> int:
    print("python:", sys.version.replace("\n", " "))
    print("torch:", torch.__version__)
    print("torch_cuda_runtime:", torch.version.cuda)
    print("ultralytics:", ultralytics.__version__)
    print("opencv:", cv2.__version__)
    try:
        ffmpeg = str(find_ffmpeg())
    except FileNotFoundError:
        ffmpeg = "NOT FOUND"
    print("ffmpeg:", ffmpeg)
    print("cuda_available:", torch.cuda.is_available())
    if not torch.cuda.is_available():
        print("ERROR: CUDA is unavailable.")
        return 1

    print("gpu:", torch.cuda.get_device_name(0))
    properties = torch.cuda.get_device_properties(0)
    print("vram_gb:", round(properties.total_memory / 1024**3, 2))
    left = torch.randn((512, 512), device="cuda")
    right = torch.randn((512, 512), device="cuda")
    result = left @ right
    torch.cuda.synchronize()
    print("gpu_smoke_value:", float(result[0, 0]))
    print("environment: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
