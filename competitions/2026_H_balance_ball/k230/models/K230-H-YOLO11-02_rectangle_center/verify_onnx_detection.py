"""Run the source ONNX on one image and save a simple YOLO11 detection preview."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import numpy as np
import onnxruntime as ort
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_calibration_dataset import INPUT_SIZE, letterbox_rgb


def xywh_to_xyxy(boxes: np.ndarray) -> np.ndarray:
    result = np.empty_like(boxes)
    result[:, 0] = boxes[:, 0] - boxes[:, 2] / 2
    result[:, 1] = boxes[:, 1] - boxes[:, 3] / 2
    result[:, 2] = boxes[:, 0] + boxes[:, 2] / 2
    result[:, 3] = boxes[:, 1] + boxes[:, 3] / 2
    return result


def nms(boxes: np.ndarray, scores: np.ndarray, threshold: float) -> list[int]:
    order = np.argsort(scores)[::-1]
    keep: list[int] = []
    while order.size:
        current = int(order[0])
        keep.append(current)
        if order.size == 1:
            break

        remaining = order[1:]
        left = np.maximum(boxes[current, 0], boxes[remaining, 0])
        top = np.maximum(boxes[current, 1], boxes[remaining, 1])
        right = np.minimum(boxes[current, 2], boxes[remaining, 2])
        bottom = np.minimum(boxes[current, 3], boxes[remaining, 3])
        intersection = np.maximum(0, right - left) * np.maximum(0, bottom - top)
        current_area = (
            (boxes[current, 2] - boxes[current, 0])
            * (boxes[current, 3] - boxes[current, 1])
        )
        remaining_area = (
            (boxes[remaining, 2] - boxes[remaining, 0])
            * (boxes[remaining, 3] - boxes[remaining, 1])
        )
        union = current_area + remaining_area - intersection
        iou = intersection / np.maximum(union, 1e-6)
        order = remaining[iou <= threshold]
    return keep


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=Path, default=Path("rectangle_center_yolo11.onnx"))
    parser.add_argument("--image", type=Path, default=Path("test.jpg"))
    parser.add_argument("--output", type=Path, default=Path("onnx_test_result.jpg"))
    parser.add_argument("--confidence", type=float, default=0.25)
    parser.add_argument("--nms", type=float, default=0.45)
    args = parser.parse_args()

    with Image.open(args.image) as source:
        input_image = letterbox_rgb(source)
    input_array = np.asarray(input_image, dtype=np.float32)
    input_array = np.transpose(input_array, (2, 0, 1))[None, ...] / 255.0

    session = ort.InferenceSession(
        str(args.model),
        providers=["CPUExecutionProvider"],
    )
    output = session.run(None, {session.get_inputs()[0].name: input_array})[0]
    if tuple(output.shape) != (1, 5, 2100):
        raise RuntimeError(f"unexpected output shape: {output.shape}")

    predictions = output[0].T
    scores = predictions[:, 4]
    selected = scores >= args.confidence
    boxes = xywh_to_xyxy(predictions[selected, :4])
    scores = scores[selected]
    keep = nms(boxes, scores, args.nms)

    preview = input_image.copy()
    draw = ImageDraw.Draw(preview)
    lines = []
    for index in keep:
        box = boxes[index]
        score = float(scores[index])
        coordinates = tuple(float(value) for value in box)
        draw.rectangle(coordinates, outline=(255, 0, 0), width=2)
        draw.text(
            (coordinates[0], max(0, coordinates[1] - 12)),
            f"steel_ball {score:.3f}",
            fill=(255, 0, 0),
        )
        lines.append(
            "score=%.6f xyxy=(%.2f, %.2f, %.2f, %.2f)"
            % (score, *coordinates)
        )

    preview.save(args.output, quality=95)
    result_path = args.output.with_suffix(".txt")
    result_path.write_text(
        "\n".join(
            [
                f"input=1x3x{INPUT_SIZE}x{INPUT_SIZE}",
                f"output={tuple(output.shape)}",
                f"detections={len(keep)}",
                *lines,
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    print(result_path.read_text(encoding="utf-8"), end="")


if __name__ == "__main__":
    main()
