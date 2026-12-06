"""K230-V09: grayscale NCC template matching.

Copy a small grayscale PGM template to TEMPLATE_PATH. Template matching is
not rotation/scale invariant; use ORB or YOLO when appearance changes strongly.
"""

import gc
import os
import time

import image
from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 480
IMAGE_HEIGHT = 320
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = (DISPLAY_HEIGHT - IMAGE_HEIGHT) // 2

TEMPLATE_PATH = "/sdcard/templates/target.pgm"
MATCH_THRESHOLD = 0.75
SEARCH_STEP = 2
SEARCH_MODE = image.SEARCH_EX
SEARCH_ROI = (0, 0, IMAGE_WIDTH, IMAGE_HEIGHT)
STATUS_MS = 1000


def run():
    sensor = None
    sensor_running = False
    display_ready = False
    media_ready = False
    clock = time.clock()
    last_report = time.ticks_ms()

    try:
        print("Loading template:", TEMPLATE_PATH)
        template = image.Image(TEMPLATE_PATH)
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
        print("K230-V09 TEMPLATE CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            gray = img.to_grayscale(copy=True)
            try:
                match = gray.find_template(template, MATCH_THRESHOLD,
                                           roi=SEARCH_ROI,
                                           step=SEARCH_STEP,
                                           search=SEARCH_MODE)
            finally:
                del gray

            if match is not None:
                img.draw_rectangle(match[0], match[1], match[2], match[3],
                                   color=(0, 255, 0), thickness=3)
                img.draw_cross(match[0] + match[2] // 2,
                               match[1] + match[3] // 2,
                               color=(255, 0, 0), size=9, thickness=2)
                status = "MATCH"
            else:
                status = "NO MATCH"

            img.draw_string_advanced(4, 4, 17, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f STATUS:%s RESULT:%s" % (clock.fps(), status, repr(match)))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V09 ERROR:", repr(exc))
        print("Check that the grayscale PGM template exists at", TEMPLATE_PATH)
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

