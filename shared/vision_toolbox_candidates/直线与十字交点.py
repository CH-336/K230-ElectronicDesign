"""K230-V03: line detection and perpendicular cross intersection."""

import gc
import math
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

LINE_THRESHOLD = 1200
THETA_MARGIN = 20
RHO_MARGIN = 20
RIGHT_ANGLE_TOLERANCE_DEG = 18
MIN_LINE_LENGTH = 45
INTERSECTION_MARGIN = 20
MAX_LINES_TO_COMPARE = 12
STATUS_MS = 1000


def line_length(line):
    dx = line.x2() - line.x1()
    dy = line.y2() - line.y1()
    return math.sqrt(dx * dx + dy * dy)


def angle_difference_180(theta_a, theta_b):
    difference = abs(theta_a - theta_b) % 180
    if difference > 90:
        difference = 180 - difference
    return difference


def intersection(line_a, line_b):
    x1, y1, x2, y2 = line_a.x1(), line_a.y1(), line_a.x2(), line_a.y2()
    x3, y3, x4, y4 = line_b.x1(), line_b.y1(), line_b.x2(), line_b.y2()
    denominator = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
    if abs(denominator) < 0.001:
        return None
    determinant_a = x1 * y2 - y1 * x2
    determinant_b = x3 * y4 - y3 * x4
    x = (determinant_a * (x3 - x4) - (x1 - x2) * determinant_b) / denominator
    y = (determinant_a * (y3 - y4) - (y1 - y2) * determinant_b) / denominator
    if not (-INTERSECTION_MARGIN <= x < IMAGE_WIDTH + INTERSECTION_MARGIN):
        return None
    if not (-INTERSECTION_MARGIN <= y < IMAGE_HEIGHT + INTERSECTION_MARGIN):
        return None
    return int(x), int(y)


def choose_cross(lines):
    usable = [line for line in lines if line_length(line) >= MIN_LINE_LENGTH]
    usable.sort(key=line_length, reverse=True)
    usable = usable[:MAX_LINES_TO_COMPARE]
    best = None
    best_score = None
    image_center = (IMAGE_WIDTH // 2, IMAGE_HEIGHT // 2)

    for index_a in range(len(usable)):
        for index_b in range(index_a + 1, len(usable)):
            line_a = usable[index_a]
            line_b = usable[index_b]
            angle_error = abs(90 - angle_difference_180(line_a.theta(), line_b.theta()))
            if angle_error > RIGHT_ANGLE_TOLERANCE_DEG:
                continue
            point = intersection(line_a, line_b)
            if point is None:
                continue
            dx = point[0] - image_center[0]
            dy = point[1] - image_center[1]
            score = dx * dx + dy * dy + int(angle_error * 100)
            if best_score is None or score < best_score:
                best = (line_a, line_b, point)
                best_score = score
    return best, len(usable)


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
        print("K230-V03 LINE/CROSS CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            gray = img.to_grayscale(copy=True)
            try:
                lines = gray.find_lines(
                    threshold=LINE_THRESHOLD,
                    theta_margin=THETA_MARGIN,
                    rho_margin=RHO_MARGIN,
                )
            finally:
                del gray

            cross, usable_count = choose_cross(lines)
            for line in lines[:MAX_LINES_TO_COMPARE]:
                img.draw_line(line.x1(), line.y1(), line.x2(), line.y2(),
                              color=(0, 100, 255), thickness=1)

            if cross is not None:
                for line in (cross[0], cross[1]):
                    img.draw_line(line.x1(), line.y1(), line.x2(), line.y2(),
                                  color=(0, 255, 0), thickness=3)
                img.draw_cross(cross[2][0], cross[2][1], color=(255, 0, 0),
                               size=12, thickness=3)
                status = "CROSS %d,%d" % cross[2]
            else:
                status = "NO CROSS"

            img.draw_string_advanced(4, 4, 17,
                                     "FPS:%.1f L:%d/%d %s" %
                                     (clock.fps(), usable_count, len(lines), status),
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f LINES:%d USABLE:%d STATUS:%s" %
                      (clock.fps(), len(lines), usable_count, status))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V03 ERROR:", repr(exc))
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

