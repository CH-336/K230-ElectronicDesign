"""K230-V08: AprilTag ID, center, translation, and rotation candidate."""

import gc
import math
import os
import time

import image
from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = 0

TAG_FAMILY = image.TAG36H11
# Initial estimate from horizontal/vertical FOV. Replace with calibrated fx/fy/cx/cy.
HORIZONTAL_FOV_DEG = 60.0
VERTICAL_FOV_DEG = 42.0
FX = (IMAGE_WIDTH / 2.0) / math.tan(math.radians(HORIZONTAL_FOV_DEG / 2.0))
FY = (IMAGE_HEIGHT / 2.0) / math.tan(math.radians(VERTICAL_FOV_DEG / 2.0))
CX = IMAGE_WIDTH / 2.0
CY = IMAGE_HEIGHT / 2.0
STATUS_MS = 1000


def degrees(radians):
    return radians * 180.0 / math.pi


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
        print("K230-V08 APRILTAG CANDIDATE START")

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            gray = img.to_grayscale(copy=True)
            try:
                tags = gray.find_apriltags(families=TAG_FAMILY,
                                           fx=FX, fy=FY, cx=CX, cy=CY)
            finally:
                del gray

            tag_status = []
            for tag in tags:
                rect = tag.rect()
                img.draw_rectangle(rect[0], rect[1], rect[2], rect[3],
                                   color=(0, 255, 0), thickness=3)
                img.draw_cross(tag.cx(), tag.cy(), color=(255, 0, 0),
                               size=10, thickness=2)
                yaw_deg = degrees(tag.y_rotation())
                label = (
                    "ID:%d Z:%.2f Y:%.1f"
                    % (tag.id(), tag.z_translation(), yaw_deg)
                )
                tag_status.append(label)
                img.draw_string_advanced(rect[0], max(0, rect[1] - 18), 14,
                                         label, color=(255, 255, 0))

            img.draw_string_advanced(4, 4, 17,
                                     "FPS:%.1f TAGS:%d" % (clock.fps(), len(tags)),
                                     color=(255, 0, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f TAGS:%s" % (clock.fps(), repr(tag_status)))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V08 ERROR:", repr(exc))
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
