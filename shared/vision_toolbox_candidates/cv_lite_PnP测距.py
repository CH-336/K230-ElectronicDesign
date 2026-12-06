"""K230-V13: rectangle detection plus PnP distance using cv_lite.

Default calibration values are placeholders copied from API-style examples.
Do not trust distance results until CAMERA_MATRIX and DIST_COEFFS are replaced.
"""

import gc
import os
import time

import cv_lite
from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
IMAGE_SHAPE = [IMAGE_HEIGHT, IMAGE_WIDTH]
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = 0

# PLACEHOLDER ONLY: replace after calibrating this exact GC2093/lens/resolution.
CAMERA_MATRIX = [
    789.1208, 0.0, 308.8212,
    0.0, 784.6402, 220.8060,
    0.0, 0.0, 1.0,
]
DIST_COEFFS = [-0.00330, -0.00998, -0.01302, -0.00806, -1.06382]
OBJECT_WIDTH_CM = 20.0
OBJECT_HEIGHT_CM = 20.0
STATUS_MS = 1000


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
                     fps=30, to_ide=False)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()
        sensor_running = True
        print("K230-V13 PNP CANDIDATE START - CALIBRATION PLACEHOLDER")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            result = cv_lite.rgb888_pnp_distance_from_corners(
                IMAGE_SHAPE,
                img.to_numpy_ref(),
                CAMERA_MATRIX,
                DIST_COEFFS,
                len(DIST_COEFFS),
                OBJECT_WIDTH_CM,
                OBJECT_HEIGHT_CM,
            )
            distance_cm = result[0]
            rect = result[1]
            corners = result[2]

            if distance_cm > 0:
                img.draw_rectangle(rect[0], rect[1], rect[2], rect[3],
                                   color=(0, 255, 0), thickness=3)
                for corner in corners:
                    img.draw_cross(corner[0], corner[1], color=(255, 0, 0),
                                   size=7, thickness=2)
                status = "DIST:%.2fcm" % distance_cm
            else:
                status = "NO RECT"

            img.draw_string_advanced(4, 4, 18, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 255, 0))
            img.draw_string_advanced(4, 27, 14, "CALIBRATION PLACEHOLDER",
                                     color=(255, 0, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f STATUS:%s" % (clock.fps(), status))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V13 ERROR:", repr(exc))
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

