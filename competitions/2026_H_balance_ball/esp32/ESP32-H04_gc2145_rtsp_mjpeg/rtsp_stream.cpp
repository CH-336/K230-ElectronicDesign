/*
 * ESP32-H04 RTSP/RTP JPEG worker.
 *
 * The camera produces YUV422 because GC2145 has no native JPEG output.
 * esp_new_jpeg converts each frame to baseline JPEG 4:2:0. The RTSP library
 * packetizes its entropy scan as RTP/JPEG (payload type 26, RFC 2435).
 */

#include <Arduino.h>
#include <ESP32-RTSPServer.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_jpeg_enc.h"
#include "esp_timer.h"

static const uint8_t JPEG_QUALITY = 60;
static const uint16_t RTSP_PORT = 554;
static const uint16_t RTP_VIDEO_PORT = 5004;

static RTSPServer rtsp_server;
static TaskHandle_t video_task_handle = nullptr;
static jpeg_enc_handle_t jpeg_encoder = nullptr;
static uint8_t* jpeg_output = nullptr;
static uint8_t* aligned_input_copy = nullptr;
static size_t jpeg_output_capacity = 0;
static size_t raw_input_capacity = 0;
static uint16_t stream_width = 0;
static uint16_t stream_height = 0;

static volatile uint32_t total_frames = 0;
static volatile uint32_t total_bytes = 0;
static volatile uint32_t total_errors = 0;
static volatile uint32_t total_capture_us = 0;
static volatile uint32_t total_copy_us = 0;
static volatile uint32_t total_encode_us = 0;
static volatile uint32_t total_send_us = 0;
static volatile uint32_t last_frame_ms = 0;

static void video_task(void* parameter)
{
    (void)parameter;
    bool first_frame_reported = false;

    while (true) {
        if (!rtsp_server.readyToSendFrame()) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        int64_t capture_start = esp_timer_get_time();
        camera_fb_t* frame = esp_camera_fb_get();
        total_capture_us += static_cast<uint32_t>(
            esp_timer_get_time() - capture_start);
        if (frame == nullptr) {
            total_errors++;
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        const uint8_t* encoder_input = frame->buf;
        if ((reinterpret_cast<uintptr_t>(encoder_input) & 0x0fU) != 0U) {
            if (aligned_input_copy == nullptr) {
                aligned_input_copy =
                    static_cast<uint8_t*>(heap_caps_aligned_alloc(
                        16,
                        raw_input_capacity,
                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
            }
            if (aligned_input_copy == nullptr
                || frame->len > raw_input_capacity) {
                Serial.println("RTSP aligned input allocation failed");
                total_errors++;
                esp_camera_fb_return(frame);
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            int64_t copy_start = esp_timer_get_time();
            memcpy(aligned_input_copy, frame->buf, frame->len);
            total_copy_us += static_cast<uint32_t>(
                esp_timer_get_time() - copy_start);
            encoder_input = aligned_input_copy;
        }

        int encoded_length = 0;
        int64_t encode_start = esp_timer_get_time();
        jpeg_error_t encode_result = jpeg_enc_process(
            jpeg_encoder,
            encoder_input,
            static_cast<int>(frame->len),
            jpeg_output,
            static_cast<int>(jpeg_output_capacity),
            &encoded_length);
        total_encode_us += static_cast<uint32_t>(
            esp_timer_get_time() - encode_start);

        if (encode_result != JPEG_ERR_OK || encoded_length <= 0) {
            Serial.printf(
                "RTSP JPEG encode failed: %d len=%d\n",
                static_cast<int>(encode_result),
                encoded_length);
            total_errors++;
            esp_camera_fb_return(frame);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }

        const size_t jpeg_length = static_cast<size_t>(encoded_length);
        if (!first_frame_reported) {
            bool valid_markers =
                jpeg_length >= 4
                && jpeg_output[0] == 0xff
                && jpeg_output[1] == 0xd8
                && jpeg_output[jpeg_length - 2] == 0xff
                && jpeg_output[jpeg_length - 1] == 0xd9;
            Serial.printf(
                "RTSP FIRST frame=%ux%u raw=%u jpeg=%u markers=%s\n",
                frame->width,
                frame->height,
                static_cast<unsigned int>(frame->len),
                static_cast<unsigned int>(jpeg_length),
                valid_markers ? "valid" : "invalid");
            first_frame_reported = true;
        }

        int64_t send_start = esp_timer_get_time();
        rtsp_server.sendRTSPFrame(
            jpeg_output,
            jpeg_length,
            JPEG_QUALITY,
            stream_width,
            stream_height);
        total_send_us += static_cast<uint32_t>(
            esp_timer_get_time() - send_start);

        esp_camera_fb_return(frame);
        total_frames++;
        total_bytes += static_cast<uint32_t>(jpeg_length);
        last_frame_ms = millis();
        taskYIELD();
    }
}

bool start_rtsp_stream(uint16_t width, uint16_t height)
{
    stream_width = width;
    stream_height = height;
    raw_input_capacity =
        static_cast<size_t>(width) * height * 2U;
    jpeg_output_capacity = raw_input_capacity;

    jpeg_enc_config_t encoder_config = DEFAULT_JPEG_ENC_CONFIG();
    encoder_config.width = width;
    encoder_config.height = height;
    encoder_config.src_type = JPEG_PIXEL_FORMAT_YCbYCr;
    encoder_config.subsampling = JPEG_SUBSAMPLE_420;
    encoder_config.quality = JPEG_QUALITY;
    encoder_config.rotate = JPEG_ROTATE_0D;
    encoder_config.task_enable = false;
    encoder_config.hfm_task_priority = 13;
    encoder_config.hfm_task_core = 1;

    jpeg_error_t open_result =
        jpeg_enc_open(&encoder_config, &jpeg_encoder);
    if (open_result != JPEG_ERR_OK) {
        Serial.printf(
            "RTSP JPEG open failed: %d\n",
            static_cast<int>(open_result));
        return false;
    }

    jpeg_output = static_cast<uint8_t*>(heap_caps_aligned_alloc(
        16,
        jpeg_output_capacity,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (jpeg_output == nullptr) {
        Serial.println("RTSP JPEG output allocation failed");
        jpeg_enc_close(jpeg_encoder);
        jpeg_encoder = nullptr;
        return false;
    }

    rtsp_server.maxRTSPClients = 1;
    if (!rtsp_server.init(
            RTSPServer::VIDEO_ONLY,
            RTSP_PORT,
            0,
            RTP_VIDEO_PORT)) {
        Serial.println("RTSP server init failed");
        heap_caps_free(jpeg_output);
        jpeg_output = nullptr;
        jpeg_enc_close(jpeg_encoder);
        jpeg_encoder = nullptr;
        return false;
    }

    BaseType_t task_result = xTaskCreatePinnedToCore(
        video_task,
        "h04_rtsp_video",
        8192,
        nullptr,
        9,
        &video_task_handle,
        1);
    if (task_result != pdPASS) {
        Serial.println("RTSP video task creation failed");
        rtsp_server.deinit();
        heap_caps_free(jpeg_output);
        jpeg_output = nullptr;
        jpeg_enc_close(jpeg_encoder);
        jpeg_encoder = nullptr;
        return false;
    }

    Serial.println("RTSP transport: RTP/JPEG payload 26, UDP preferred");
    Serial.println("RTSP URL: rtsp://192.168.5.1/a");
    return true;
}

void print_rtsp_stats()
{
    static uint32_t previous_ms = 0;
    static uint32_t previous_frames = 0;
    static uint32_t previous_bytes = 0;
    static uint32_t previous_capture_us = 0;
    static uint32_t previous_copy_us = 0;
    static uint32_t previous_encode_us = 0;
    static uint32_t previous_send_us = 0;

    uint32_t now_ms = millis();
    uint32_t elapsed_ms = now_ms - previous_ms;
    if (elapsed_ms < 5000) {
        return;
    }

    uint32_t frames = total_frames;
    uint32_t bytes = total_bytes;
    uint32_t frame_delta = frames - previous_frames;
    uint32_t byte_delta = bytes - previous_bytes;
    uint32_t capture_delta =
        total_capture_us - previous_capture_us;
    uint32_t copy_delta =
        total_copy_us - previous_copy_us;
    uint32_t encode_delta =
        total_encode_us - previous_encode_us;
    uint32_t send_delta =
        total_send_us - previous_send_us;

    float fps = 1000.0f * static_cast<float>(frame_delta)
        / static_cast<float>(elapsed_ms);
    float megabits_per_second =
        8.0f * static_cast<float>(byte_delta)
        / (1000.0f * static_cast<float>(elapsed_ms));
    float capture_ms = frame_delta > 0
        ? static_cast<float>(capture_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    float copy_ms = frame_delta > 0
        ? static_cast<float>(copy_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    float encode_ms = frame_delta > 0
        ? static_cast<float>(encode_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    float send_ms = frame_delta > 0
        ? static_cast<float>(send_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    bool active = frame_delta > 0
        && (now_ms - last_frame_ms) < 1500U;

    Serial.printf(
        "RTSP active=%s fps=%.1f rate=%.2fMbit/s "
        "capture=%.1fms copy=%.1fms encode=%.1fms "
        "send=%.1fms errors=%u\n",
        active ? "yes" : "no",
        fps,
        megabits_per_second,
        capture_ms,
        copy_ms,
        encode_ms,
        send_ms,
        total_errors);

    previous_ms = now_ms;
    previous_frames = frames;
    previous_bytes = bytes;
    previous_capture_us = total_capture_us;
    previous_copy_us = total_copy_us;
    previous_encode_us = total_encode_us;
    previous_send_us = total_send_us;
}
