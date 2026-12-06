"""K230-V04: select one target from multiple LAB blobs."""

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
SELECTION_MODE = "NEAREST_PREVIOUS"  # LARGEST / NEAREST_CENTER / NEAREST_PREVIOUS
MAX_TRACK_JUMP = 120
LOST_HOLD_FRAMES = 3
STATUS_MS = 1000


def distance_sq(point_a, point_b):
    dx = point_a[0] - point_b[0]
    dy = point_a[1] - point_b[1]
    return dx * dx + dy * dy


def choose_target(blobs, previous_center):
    if not blobs:
        return None
    best = None
    best_score = None
    for blob in blobs:
        center = (blob.cx(), blob.cy())
        if SELECTION_MODE == "LARGEST":
            score = -blob.pixels()
        elif SELECTION_MODE == "NEAREST_CENTER":
            score = distance_sq(center, (IMAGE_WIDTH // 2, IMAGE_HEIGHT // 2))
        else:
            if previous_center is None:
                score = distance_sq(center, (IMAGE_WIDTH // 2, IMAGE_HEIGHT // 2))
            else:
                score = distance_sq(center, previous_center)
                if score > MAX_TRACK_JUMP * MAX_TRACK_JUMP:
                    continue
        if best_score is None or score < best_score:
            best = blob
            best_score = score
    return best


def run():
    sensor = None
    sensor_running = False
    display_ready = False
    media_ready = False
    previous_center = None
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
        print("K230-V04 MULTI TARGET CANDIDATE START MODE:", SELECTION_MODE)

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            work = img.to_rgb565(copy=True)
            try:
                blobs = work.find_blobs(
                    TARGET_THRESHOLDS,
                    pixels_threshold=PIXELS_THRESHOLD,
                    area_threshold=AREA_THRESHOLD,
                    merge=False,
                )
                selected = choose_target(blobs, previous_center)
            finally:
                del work

            for blob in blobs:
                img.draw_rectangle(blob.x(), blob.y(), blob.w(), blob.h(),
                                   color=(0, 100, 255), thickness=1)

            if selected is not None:
                previous_center = (selected.cx(), selected.cy())
                miss_count = 0
                img.draw_rectangle(selected.x(), selected.y(), selected.w(), selected.h(),
                                   color=(0, 255, 0), thickness=3)
                img.draw_cross(selected.cx(), selected.cy(), color=(255, 0, 0),
                               size=10, thickness=2)
                status = "FRESH %d,%d" % previous_center
            elif previous_center is not None and miss_count < LOST_HOLD_FRAMES:
                miss_count += 1
                img.draw_cross(previous_center[0], previous_center[1],
                               color=(255, 255, 0), size=8, thickness=1)
                status = "HOLD %d/%d" % (miss_count, LOST_HOLD_FRAMES)
            else:
                previous_center = None
                miss_count = 0
                status = "LOST"

            img.draw_string_advanced(4, 4, 17,
                                     "FPS:%.1f N:%d %s" % (clock.fps(), len(blobs), status),
                                     color=(255, 255, 0))
            img.draw_string_advanced(4, 25, 15, "MODE:%s" % SELECTION_MODE,
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f CANDIDATES:%d STATUS:%s" % (clock.fps(), len(blobs), status))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V04 ERROR:", repr(exc))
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

