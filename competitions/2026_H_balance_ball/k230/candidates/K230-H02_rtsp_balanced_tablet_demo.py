"""
K230-H02 - H-problem requirement 1 balanced RTSP tablet demo

Status: CANDIDATE / NOT HARDWARE VERIFIED

The K230 creates a 2.4 GHz Wi-Fi access point and publishes a 960x540 H.264
RTSP stream. The tablet directly displays and records the stream in Onvier.

This candidate intentionally contains no steel-ball detection and no actuator
control. Future recognition should use a separate low-resolution sensor channel
instead of processing this display stream. Run it from CanMV IDE first; copy it
to /sdcard/main.py only after the bench test passes.
"""

import os
import time
import uctypes
import network
import multimedia as mm

from media.vencoder import *
from media.sensor import *
from media.media import *


CANDIDATE_ID = "K230-H02"

# /sdcard/main.py starts before the external Wi-Fi and camera hardware reach
# the same ready state as an IDE manual run. H06 hardware testing showed that
# a deterministic three-second settle wait fixes this offline-startup race.
BOOT_START_DELAY_MS = 3000

# Direct K230-to-tablet demo. Change to "STA" only when both devices must join
# an existing 2.4 GHz router.
NETWORK_MODE = "AP"

AP_SSID = "CHANGE_ME_SSID"
AP_PASSWORD = "CHANGE_ME_PASSWORD"

STA_SSID = "CHANGE_ME"
STA_PASSWORD = "CHANGE_ME"
NETWORK_TIMEOUT_S = 15

# Standard RTSP port 554 can be omitted from the tablet URL. A one-letter
# session keeps manual entry short.
RTSP_PORT = 554
RTSP_SESSION = "a"

# The current CanMV V1.8/v0.6 RTSP example sends copied bytes. Although this
# firmware exposes a physical-address method, the tablet did not receive a
# decodable stream through that path, so K230-H02 deliberately uses bytes.
RTSP_SEND_MODE = "bytes"

# qHD is a compromise between the verified 640x360 fallback and unnecessary
# 720p load. It has 2.25x the pixels of H01 but only 56.25% of 1280x720.
VIDEO_WIDTH = 960
VIDEO_HEIGHT = 540
VIDEO_BIT_RATE_KBPS = 1600
VIDEO_FPS = 25
# A shorter GOP improves startup/recovery time without changing the RTSP URL.
VIDEO_GOP = 10
VENC_BUFFER_COUNT = 8


def wait_for_ip(nic, timeout_s):
    start_ms = time.ticks_ms()
    timeout_ms = timeout_s * 1000

    while True:
        ip_address = nic.ifconfig()[0]
        if ip_address != "0.0.0.0":
            return ip_address

        if time.ticks_diff(time.ticks_ms(), start_ms) >= timeout_ms:
            raise RuntimeError("network did not obtain an IP address")

        os.exitpoint()
        time.sleep_ms(100)


def start_network():
    if NETWORK_MODE == "AP":
        if len(AP_PASSWORD) < 8:
            raise ValueError("AP_PASSWORD must contain at least 8 characters")

        nic = network.WLAN(network.AP_IF)
        nic.config(ssid=AP_SSID, key=AP_PASSWORD)
        nic.active(True)
        ip_address = wait_for_ip(nic, NETWORK_TIMEOUT_S)

        print("[%s] Wi-Fi AP ready" % CANDIDATE_ID)
        print("SSID:", AP_SSID)
        print("PASSWORD:", AP_PASSWORD)
        print("NETWORK:", nic.ifconfig())
        return nic, ip_address

    if NETWORK_MODE == "STA":
        if STA_SSID == "CHANGE_ME":
            raise ValueError("set STA_SSID and STA_PASSWORD before using STA mode")

        nic = network.WLAN(network.STA_IF)
        nic.active(True)
        nic.connect(STA_SSID, STA_PASSWORD)

        start_ms = time.ticks_ms()
        while not nic.isconnected():
            if time.ticks_diff(time.ticks_ms(), start_ms) >= NETWORK_TIMEOUT_S * 1000:
                raise RuntimeError("Wi-Fi STA connection timed out")
            os.exitpoint()
            time.sleep_ms(100)

        ip_address = wait_for_ip(nic, NETWORK_TIMEOUT_S)
        print("[%s] Wi-Fi STA connected" % CANDIDATE_ID)
        print("NETWORK:", nic.ifconfig())
        return nic, ip_address

    raise ValueError("NETWORK_MODE must be 'AP' or 'STA'")


class BallRtspStream:
    def __init__(self):
        self.width = ALIGN_UP(VIDEO_WIDTH, 16)
        self.height = VIDEO_HEIGHT
        # CanMV V1.8/v0.6 API allocates the VENC channel in Encoder.Create().
        self.venc_chn = None

        self.sensor = None
        self.encoder = None
        self.link = None
        self.rtsp_server = None

        self.encoder_created = False
        self.encoder_started = False
        self.sensor_started = False
        self.rtsp_started = False

    def start(self):
        self.sensor = Sensor()
        self.sensor.reset()
        self.sensor.set_framesize(
            width=self.width,
            height=self.height,
            alignment=12,
        )
        self.sensor.set_pixformat(Sensor.YUV420SP)

        self.encoder = Encoder()
        self.encoder.SetOutBufs(
            VENC_BUFFER_COUNT,
            self.width,
            self.height,
        )

        channel_attributes = ChnAttrStr(
            self.encoder.PAYLOAD_TYPE_H264,
            self.encoder.H264_PROFILE_BASELINE,
            self.width,
            self.height,
            bit_rate=VIDEO_BIT_RATE_KBPS,
            gopLen=VIDEO_GOP,
            src_frame_rate=VIDEO_FPS,
            dst_frame_rate=VIDEO_FPS,
        )
        self.encoder.Create(channel_attributes)
        self.encoder_created = True
        self.venc_chn = self.encoder.chn

        self.link = MediaManager.link(
            self.sensor.bind_info()["src"],
            (VIDEO_ENCODE_MOD_ID, VENC_DEV_ID, self.venc_chn),
        )

        self.rtsp_server = mm.rtsp_server()
        self.rtsp_server.rtspserver_init(RTSP_PORT)
        self.rtsp_server.rtspserver_createsession(
            RTSP_SESSION,
            mm.multi_media_type.media_h264,
            False,
        )
        self.rtsp_server.rtspserver_start()
        self.rtsp_started = True

        self.encoder.Start()
        self.encoder_started = True
        self.sensor.run()
        self.sensor_started = True

    def run_forever(self):
        stream_data = StreamData()
        packet_count = 0
        byte_count = 0
        last_report_ms = time.ticks_ms()

        print("RTSP send mode:", RTSP_SEND_MODE)

        while True:
            os.exitpoint()

            get_stream_result = self.encoder.GetStream(stream_data)
            if get_stream_result not in (0, None):
                continue

            try:
                for pack_index in range(stream_data.pack_cnt):
                    data_size = stream_data.data_size[pack_index]
                    payload = bytes(
                        uctypes.bytearray_at(
                            stream_data.data[pack_index],
                            data_size,
                        )
                    )
                    self.rtsp_server.rtspserver_sendvideodata(
                        RTSP_SESSION,
                        payload,
                        data_size,
                        1000,
                    )
                    packet_count += 1
                    byte_count += data_size
            finally:
                self.encoder.ReleaseStream(stream_data)

            now_ms = time.ticks_ms()
            if time.ticks_diff(now_ms, last_report_ms) >= 5000:
                print(
                    "[%s] VENC alive: packets=%d bytes=%d"
                    % (CANDIDATE_ID, packet_count, byte_count)
                )
                packet_count = 0
                byte_count = 0
                last_report_ms = now_ms

    def stop(self):
        if self.sensor_started:
            try:
                self.sensor.stop()
            except BaseException as error:
                print("sensor stop warning:", error)
            self.sensor_started = False

        if self.link is not None:
            try:
                self.link.destroy()
            except BaseException as error:
                print("media unlink warning:", error)
            self.link = None

        if self.encoder_started:
            try:
                self.encoder.Stop()
            except BaseException as error:
                print("encoder stop warning:", error)
            self.encoder_started = False

        if self.encoder_created:
            try:
                self.encoder.Destroy()
            except BaseException as error:
                print("encoder destroy warning:", error)
            self.encoder_created = False

        try:
            MediaManager.deinit()
        except BaseException as error:
            print("media manager cleanup warning:", error)

        if self.rtsp_started:
            try:
                self.rtsp_server.rtspserver_stop()
                self.rtsp_server.rtspserver_deinit()
            except BaseException as error:
                print("RTSP stop warning:", error)
            self.rtsp_started = False


def main():
    os.exitpoint(os.EXITPOINT_ENABLE)

    if BOOT_START_DELAY_MS > 0:
        print(
            "[%s] boot settle wait: %dms"
            % (CANDIDATE_ID, BOOT_START_DELAY_MS)
        )
        boot_wait_start_ms = time.ticks_ms()
        while time.ticks_diff(
            time.ticks_ms(),
            boot_wait_start_ms,
        ) < BOOT_START_DELAY_MS:
            os.exitpoint()
            time.sleep_ms(50)

    nic = None
    stream = BallRtspStream()

    try:
        nic, ip_address = start_network()
        stream.start()

        if RTSP_PORT == 554:
            rtsp_url = "rtsp://%s/%s" % (ip_address, RTSP_SESSION)
        else:
            rtsp_url = "rtsp://%s:%d/%s" % (
                ip_address,
                RTSP_PORT,
                RTSP_SESSION,
            )
        print("[%s] CANDIDATE stream started" % CANDIDATE_ID)
        print("Open this URL on the tablet:")
        print(rtsp_url)
        print("Start direct RTSP recording in Onvier before each scored test.")

        stream.run_forever()
    except KeyboardInterrupt:
        print("[%s] stopped by user" % CANDIDATE_ID)
    except BaseException as error:
        # CanMV V1.8-2-gdb23dc4 does not provide sys.print_exception().
        # Print a compact message, then re-raise so CanMV IDE shows the
        # original traceback instead of hiding it behind the error handler.
        print("[%s] runtime failure: %r" % (CANDIDATE_ID, error))
        raise
    finally:
        stream.stop()

        # On the current rt-smart firmware the WLAN interface is always active
        # and active(False) only prints a warning. STA can still disconnect.
        if nic is not None and NETWORK_MODE == "STA":
            try:
                nic.disconnect()
            except BaseException as error:
                print("STA disconnect warning:", error)

        os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
        time.sleep_ms(100)
        print("[%s] cleanup complete" % CANDIDATE_ID)


if __name__ == "__main__":
    main()
