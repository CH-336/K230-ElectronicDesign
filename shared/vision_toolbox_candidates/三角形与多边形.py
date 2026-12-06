"""K230-V06: contour vertex-count shape classifier using cv2.

This route is a compatibility candidate because cv2/ulab details may change
between CanMV daily builds. Rectangle-only tasks should prefer K230-01/cv_lite.
"""

import gc
import os
import time

import cv2
from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 480
IMAGE_HEIGHT = 320
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - IMAGE_HEIGHT) // 2

BINARY_THRESHOLD = 100
INVERT_BINARY = True
MIN_CONTOUR_AREA = 500
MAX_CONTOUR_AREA = 120000
APPROX_EPSILON_RATIO = 0.035
MAX_CONTOURS_TO_DRAW = 20
STATUS_MS = 1000


def shape_name(vertex_count):
    if vertex_count == 3:
        return "TRIANGLE"
    if vertex_count == 4:
        return "QUAD"
    if vertex_count == 5:
        return "PENTAGON"
    if 6 <= vertex_count <= 8:
        return "POLYGON"
    if vertex_count > 8:
        return "ROUND"
    return "UNKNOWN"


def find_shapes(img):
    rgb = img.to_numpy_ref()
    gray_np = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    binary_mode = cv2.THRESH_BINARY_INV if INVERT_BINARY else cv2.THRESH_BINARY
    _, binary = cv2.threshold(gray_np, BINARY_THRESHOLD, 255, binary_mode)
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    shapes = []

    for contour in contours:
        area = cv2.contourArea(contour)
        if area < MIN_CONTOUR_AREA or area > MAX_CONTOUR_AREA:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0:
            continue
        approximate = cv2.approxPolyDP(contour, APPROX_EPSILON_RATIO * perimeter, True)
        x, y, width, height = cv2.boundingRect(approximate)
        shapes.append((x, y, width, height, len(approximate), int(area)))

    shapes.sort(key=lambda item: item[5], reverse=True)
    return shapes[:MAX_CONTOURS_TO_DRAW]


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
        print("K230-V06 POLYGON CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            shapes = find_shapes(img)
            for shape in shapes:
                x, y, width, height, vertices, _ = shape
                name = shape_name(vertices)
                img.draw_rectangle(x, y, width, height, color=(0, 255, 0), thickness=2)
                img.draw_string_advanced(x, max(0, y - 18), 14,
                                         "%s V:%d" % (name, vertices),
                                         color=(255, 255, 0))

            status = "COUNT:%d" % len(shapes)
            img.draw_string_advanced(4, 4, 17, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 0, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f SHAPES:%s" % (clock.fps(), repr(shapes)))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V06 ERROR:", repr(exc))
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

