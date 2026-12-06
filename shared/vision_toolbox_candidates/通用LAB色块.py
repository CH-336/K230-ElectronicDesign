"""K230-V01: generic LAB color blob detector.

Status: CANDIDATE. Hardware-specific thresholds must be measured.
The RGB888 frame is displayed; a temporary RGB565 copy is used by find_blobs.
"""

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

# OpenMV LAB threshold: (L_min, L_max, A_min, A_max, B_min, B_max).
# These values are examples only. Use CanMV threshold editor on real targets.
COLOR_THRESHOLDS = [
    (20, 100, 20, 127, -20, 127),   # example red
]
COLOR_NAME = "TARGET"
PIXELS_THRESHOLD = 120
AREA_THRESHOLD = 120
MIN_DENSITY = 0.25
MAX_ASPECT_RATIO = 5.0
MERGE_BLOBS = True
STATUS_MS = 1000


def choose_blob(blobs):
    best = None
    best_score = None
    valid_count = 0
    for blob in blobs:
        area = blob.w() * blob.h()
        if area <= 0:
            continue
        density = blob.pixels() / area
        ratio = max(blob.w(), blob.h()) / max(1, min(blob.w(), blob.h()))
        if density < MIN_DENSITY or ratio > MAX_ASPECT_RATIO:
            continue
        valid_count += 1
        score = blob.pixels()
        if best_score is None or score > best_score:
            best = blob
            best_score = score
    return best, valid_count


def run():
    sensor = None
    sensor_running = False
    display_ready = False
    media_ready = False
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
        print("K230-V01 LAB BLOB CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            work = img.to_rgb565(copy=True)
            try:
                raw = work.find_blobs(
                    COLOR_THRESHOLDS,
                    pixels_threshold=PIXELS_THRESHOLD,
                    area_threshold=AREA_THRESHOLD,
                    merge=MERGE_BLOBS,
                    margin=3,
                )
                best, valid_count = choose_blob(raw)
            finally:
                del work

            if best is not None:
                img.draw_rectangle(best.x(), best.y(), best.w(), best.h(),
                                   color=(0, 255, 0), thickness=2)
                img.draw_cross(best.cx(), best.cy(), color=(255, 0, 0),
                               size=9, thickness=2)
                status = "%s %d,%d" % (COLOR_NAME, best.cx(), best.cy())
            else:
                status = "NO TARGET"

            img.draw_string_advanced(4, 4, 18, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 255, 0))
            img.draw_string_advanced(4, 26, 16, "RAW:%d VALID:%d" % (len(raw), valid_count),
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f RAW:%d VALID:%d STATUS:%s" %
                      (clock.fps(), len(raw), valid_count, status))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V01 ERROR:", repr(exc))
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

