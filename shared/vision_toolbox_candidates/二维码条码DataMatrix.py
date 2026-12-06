"""K230-V07: QR, DataMatrix, or one-dimensional barcode reader."""

import gc
import os
import time

from media.display import Display
from media.media import MediaManager
from media.sensor import Sensor


IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
DISPLAY_WIDTH = 800
DISPLAY_HEIGHT = 480
DISPLAY_X = (DISPLAY_WIDTH - IMAGE_WIDTH) // 2
DISPLAY_Y = 0

CODE_MODE = "QR"  # QR / DATAMATRIX / BARCODE
DATAMATRIX_EFFORT = 200
STATUS_MS = 1000


def detect_codes(gray):
    if CODE_MODE == "QR":
        return gray.find_qrcodes()
    if CODE_MODE == "DATAMATRIX":
        return gray.find_datamatrices(effort=DATAMATRIX_EFFORT)
    if CODE_MODE == "BARCODE":
        return gray.find_barcodes()
    raise ValueError("Unknown CODE_MODE: " + CODE_MODE)


def payload_text(code):
    try:
        return str(code.payload())
    except BaseException:
        return "DECODED"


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
        print("K230-V07 CODE READER CANDIDATE START MODE:", CODE_MODE)

        while True:
            os.exitpoint()
            clock.tick()
            img = sensor.snapshot()
            gray = img.to_grayscale(copy=True)
            try:
                codes = detect_codes(gray)
            finally:
                del gray

            payloads = []
            for code in codes:
                rect = code.rect()
                text = payload_text(code)
                payloads.append(text)
                img.draw_rectangle(rect[0], rect[1], rect[2], rect[3],
                                   color=(0, 255, 0), thickness=3)
                img.draw_cross(code.cx(), code.cy(), color=(255, 0, 0),
                               size=10, thickness=2)
                img.draw_string_advanced(rect[0], max(0, rect[1] - 18), 14,
                                         text[:24], color=(255, 255, 0))

            status = "%s COUNT:%d" % (CODE_MODE, len(codes))
            img.draw_string_advanced(4, 4, 17, "FPS:%.1f %s" % (clock.fps(), status),
                                     color=(255, 0, 0))
            Display.show_image(img, x=DISPLAY_X, y=DISPLAY_Y)

            now = time.ticks_ms()
            if time.ticks_diff(now, last_report) >= STATUS_MS:
                print("FPS:%.1f MODE:%s COUNT:%d PAYLOADS:%s" %
                      (clock.fps(), CODE_MODE, len(codes), repr(payloads)))
                last_report = now
                gc.collect()

    except KeyboardInterrupt:
        print("Stopped by user")
    except BaseException as exc:
        print("K230-V07 ERROR:", repr(exc))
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

