"""K230-V09B: ORB keypoint matching for rotation/scale-tolerant relocation.

Copy a grayscale template to /sdcard/templates/target.pgm. This candidate
computes its reference descriptor at startup, so no descriptor tool is needed.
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
KEYPOINT_THRESHOLD = 20
MAX_KEYPOINTS = 100
SCALE_FACTOR = 1.5
MATCH_THRESHOLD = 85
FILTER_OUTLIERS = True
STATUS_MS = 1000


def run():
    sensor = None
    sensor_running = False
    display_ready = False
    media_ready = False
    clock = time.clock()
    last_report = time.ticks_ms()

    try:
        print("Loading ORB template:", TEMPLATE_PATH)
        template = image.Image(TEMPLATE_PATH)
        reference = template.find_keypoints(
            threshold=KEYPOINT_THRESHOLD,
            normalized=False,
            scale_factor=SCALE_FACTOR,
            max_keypoints=MAX_KEYPOINTS,
        )
        if reference is None:
            raise RuntimeError("No keypoints in template")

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
        print("K230-V09B ORB CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            gray = img.to_grayscale(copy=True)
            try:
                current = gray.find_keypoints(
                    threshold=KEYPOINT_THRESHOLD,
                    normalized=False,
                    scale_factor=SCALE_FACTOR,
                    max_keypoints=MAX_KEYPOINTS,
                )
                match = None
                if current is not None:
                    match = image.match_descriptor(
                        reference,
                        current,
                        threshold=MATCH_THRESHOLD,
                        filter_outliers=FILTER_OUTLIERS,
                    )
            finally:
                del gray

            if match is not None:
                img.draw_cross(match.cx(), match.cy(), color=(0, 255, 0),
                               size=14, thickness=3)
                status = "MATCH N:%d R:%.1f" % (match.count(), match.theta())
            else:
                status = "NO MATCH"

            img.draw_string_advanced(4, 4, 17, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 255, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f STATUS:%s" % (clock.fps(), status))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V09B ERROR:", repr(exc))
        print("Check template path and match_descriptor API on the current firmware")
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

