"""K230-V02: cv_lite Hough circle and concentric-ring candidate."""

import gc
import math
import os
import time

import cv_lite
from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 480
IMAGE_HEIGHT = 320
IMAGE_SHAPE = [IMAGE_HEIGHT, IMAGE_WIDTH]
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - IMAGE_HEIGHT) // 2

DP = 1
MIN_CENTER_DISTANCE = 24
CANNY_HIGH = 90
ACCUMULATOR_THRESHOLD = 24
MIN_RADIUS = 8
MAX_RADIUS = 120
CONCENTRIC_CENTER_TOLERANCE = 12
STATUS_MS = 1000


def parse_circles(raw):
    circles = []
    if not raw:
        return circles
    for index in range(0, len(raw) - 2, 3):
        circles.append((int(raw[index]), int(raw[index + 1]), int(raw[index + 2])))
    return circles


def choose_circle(circles):
    if not circles:
        return None
    image_center = (IMAGE_WIDTH // 2, IMAGE_HEIGHT // 2)
    best = None
    best_score = None
    for circle in circles:
        dx = circle[0] - image_center[0]
        dy = circle[1] - image_center[1]
        score = dx * dx + dy * dy - circle[2] * circle[2]
        if best_score is None or score < best_score:
            best = circle
            best_score = score
    return best


def count_concentric(circles, reference):
    if reference is None:
        return 0
    count = 0
    limit_sq = CONCENTRIC_CENTER_TOLERANCE * CONCENTRIC_CENTER_TOLERANCE
    for circle in circles:
        dx = circle[0] - reference[0]
        dy = circle[1] - reference[1]
        if dx * dx + dy * dy <= limit_sq:
            count += 1
    return count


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
        print("K230-V02 CIRCLE CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            raw = cv_lite.rgb888_find_circles(
                IMAGE_SHAPE,
                img.to_numpy_ref(),
                DP,
                MIN_CENTER_DISTANCE,
                CANNY_HIGH,
                ACCUMULATOR_THRESHOLD,
                MIN_RADIUS,
                MAX_RADIUS,
            )
            circles = parse_circles(raw)
            best = choose_circle(circles)
            concentric_count = count_concentric(circles, best)

            for circle in circles:
                color = (0, 255, 0) if circle == best else (0, 120, 255)
                img.draw_circle(circle[0], circle[1], circle[2], color=color, thickness=2)
            if best is not None:
                img.draw_cross(best[0], best[1], color=(255, 0, 0), size=9, thickness=2)
                status = (
                    "CIRCLE %d,%d R:%d RINGS:%d"
                    % (best[0], best[1], best[2], concentric_count)
                )
            else:
                status = "NO CIRCLE"

            img.draw_string_advanced(4, 4, 17, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f COUNT:%d STATUS:%s" % (clock.fps(), len(circles), status))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V02 ERROR:", repr(exc))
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
