"""K230-V10: dynamic ROI color target tracker with short prediction."""

import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 480
IMAGE_HEIGHT = 320
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - IMAGE_HEIGHT) // 2

TARGET_THRESHOLDS = [(20, 100, 20, 127, -20, 127)]
PIXELS_THRESHOLD = 80
AREA_THRESHOLD = 80
LOCAL_ROI_HALF_WIDTH = 90
LOCAL_ROI_HALF_HEIGHT = 70
MAX_LOCAL_JUMP = 100
PREDICTION_GAIN = 0.65
CENTER_SMOOTH_ALPHA = 0.55
LOCAL_MISS_BEFORE_GLOBAL = 3
GLOBAL_MISS_BEFORE_LOST = 8
STATUS_MS = 1000


def clip_roi(center_x, center_y, half_width, half_height):
    x = max(0, int(center_x - half_width))
    y = max(0, int(center_y - half_height))
    x2 = min(IMAGE_WIDTH, int(center_x + half_width))
    y2 = min(IMAGE_HEIGHT, int(center_y + half_height))
    return (x, y, max(1, x2 - x), max(1, y2 - y))


def distance_sq(point_a, point_b):
    dx = point_a[0] - point_b[0]
    dy = point_a[1] - point_b[1]
    return dx * dx + dy * dy


def choose_blob(blobs, reference):
    if not blobs:
        return None
    best = None
    best_score = None
    for blob in blobs:
        center = (blob.cx(), blob.cy())
        if reference is None:
            score = -blob.pixels()
        else:
            score = distance_sq(center, reference) - blob.pixels() * 2
            if distance_sq(center, reference) > MAX_LOCAL_JUMP * MAX_LOCAL_JUMP:
                continue
        if best_score is None or score < best_score:
            best = blob
            best_score = score
    return best


def smooth(previous, measured):
    if previous is None:
        return measured
    return (
        int(previous[0] + CENTER_SMOOTH_ALPHA * (measured[0] - previous[0])),
        int(previous[1] + CENTER_SMOOTH_ALPHA * (measured[1] - previous[1])),
    )


def run():
    sensor = None
    sensor_running = False
    display_ready = False
    media_ready = False
    filtered_center = None
    previous_center = None
    velocity = (0, 0)
    miss_count = 0
    clock = time.clock()
    last_report = time.ticks_ms()

    try:
        sensor = Sensor()
        sensor.reset()
        sensor.set_framesize(width=IMAGE_WIDTH, height=IMAGE_HEIGHT)
        sensor.set_pixformat(Sensor.RGB888)
        Display.init(Display.ST7701, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT,
                     fps=60, to_ide=False)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()
        sensor_running = True
        print("K230-V10 DYNAMIC ROI TRACKER CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            predicted = None
            search_roi = (0, 0, IMAGE_WIDTH, IMAGE_HEIGHT)
            mode = "GLOBAL"

            if filtered_center is not None and miss_count < LOCAL_MISS_BEFORE_GLOBAL:
                predicted = (
                    int(filtered_center[0] + velocity[0] * PREDICTION_GAIN),
                    int(filtered_center[1] + velocity[1] * PREDICTION_GAIN),
                )
                search_roi = clip_roi(predicted[0], predicted[1],
                                      LOCAL_ROI_HALF_WIDTH, LOCAL_ROI_HALF_HEIGHT)
                mode = "LOCAL"

            work = img.to_rgb565(copy=True)
            try:
                blobs = work.find_blobs(
                    TARGET_THRESHOLDS,
                    roi=search_roi,
                    pixels_threshold=PIXELS_THRESHOLD,
                    area_threshold=AREA_THRESHOLD,
                    merge=True,
                )
                selected = choose_blob(blobs, predicted if mode == "LOCAL" else None)
            finally:
                del work

            img.draw_rectangle(search_roi[0], search_roi[1], search_roi[2], search_roi[3],
                               color=(0, 100, 255), thickness=1)

            if selected is not None:
                measured = (selected.cx(), selected.cy())
                previous_center = filtered_center
                filtered_center = smooth(filtered_center, measured)
                if previous_center is not None:
                    velocity = (filtered_center[0] - previous_center[0],
                                filtered_center[1] - previous_center[1])
                miss_count = 0
                img.draw_rectangle(selected.x(), selected.y(), selected.w(), selected.h(),
                                   color=(0, 255, 0), thickness=3)
                status = "%s FRESH %d,%d" % (mode, filtered_center[0], filtered_center[1])
            else:
                miss_count += 1
                if filtered_center is not None and miss_count <= GLOBAL_MISS_BEFORE_LOST:
                    filtered_center = (
                        filtered_center[0] + velocity[0],
                        filtered_center[1] + velocity[1],
                    )
                    status = (
                        "%s PREDICT %d/%d"
                        % (mode, miss_count, GLOBAL_MISS_BEFORE_LOST)
                    )
                else:
                    filtered_center = None
                    previous_center = None
                    velocity = (0, 0)
                    miss_count = 0
                    status = "LOST"

            if filtered_center is not None:
                img.draw_cross(filtered_center[0], filtered_center[1],
                               color=(255, 0, 0), size=10, thickness=2)
            if predicted is not None:
                img.draw_cross(predicted[0], predicted[1],
                               color=(255, 255, 0), size=5, thickness=1)

            img.draw_string_advanced(4, 4, 16,
                                     "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f STATUS:%s V:%s" % (clock.fps(), status, repr(velocity)))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V10 ERROR:", repr(exc))
    finally:
        if sensor_running:
            sensor.stop()
        if display_ready:
            Display.deinit()
        if media_ready:
            MediaManager.deinit()
        gc.collect()
        print("Cleanup complete")


if __name__ == "__main__":
    run()
