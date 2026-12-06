/*
 * Minimal MJPEG HTTP server derived from Espressif's Apache-2.0 licensed
 * Arduino CameraWebServer example. Only image transmission and diagnostics
 * are retained.
 */

#include <Arduino.h>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_jpeg_enc.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "lwip/tcp.h"

static const char *STREAM_CONTENT_TYPE =
    "multipart/x-mixed-replace;boundary=esp32h03frame";
static const char *STREAM_BOUNDARY =
    "\r\n--esp32h03frame\r\n";
static const char *STREAM_PART =
    "Content-Type: image/jpeg\r\n"
    "Content-Length: %u\r\n"
    "X-Sequence: %u\r\n\r\n";

static const uint8_t SOFTWARE_JPEG_QUALITY = 60;

static httpd_handle_t control_httpd = nullptr;
static httpd_handle_t stream_httpd = nullptr;
static SemaphoreHandle_t stream_lock = nullptr;

static uint16_t runtime_camera_pid = 0;
static bool runtime_native_jpeg = false;
static uint16_t runtime_width = 0;
static uint16_t runtime_height = 0;

static volatile uint32_t total_frames = 0;
static volatile uint32_t total_bytes = 0;
static volatile uint32_t total_errors = 0;
static volatile uint32_t total_capture_us = 0;
static volatile uint32_t total_copy_us = 0;
static volatile uint32_t total_encode_us = 0;
static volatile uint32_t total_send_us = 0;
static volatile bool stream_connected = false;

static void set_no_cache_headers(httpd_req_t *request)
{
    httpd_resp_set_hdr(
        request,
        "Cache-Control",
        "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(request, "Pragma", "no-cache");
    httpd_resp_set_hdr(request, "Expires", "0");
    httpd_resp_set_hdr(request, "Access-Control-Allow-Origin", "*");
}

static void enable_low_latency_socket(httpd_req_t *request)
{
    int socket_fd = httpd_req_to_sockfd(request);
    int enabled = 1;
    setsockopt(
        socket_fd,
        IPPROTO_TCP,
        TCP_NODELAY,
        &enabled,
        sizeof(enabled));
}

static esp_err_t root_handler(httpd_req_t *request)
{
    static const char PAGE[] PROGMEM = R"HTML(
<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32-H03 New JPEG Video</title>
  <style>
    html,body{margin:0;width:100%;height:100%;background:#000;color:#ddd;
      font-family:system-ui,sans-serif;overflow:hidden}
    img{display:block;width:100%;height:100%;object-fit:contain}
    #info{position:fixed;left:8px;top:8px;padding:5px 8px;
      background:#000a;border-radius:5px;font-size:12px}
  </style>
</head>
<body>
  <img id="video" alt="ESP32-H03 stream">
  <div id="info">connecting...</div>
  <script>
    document.getElementById('video').src =
      'http://' + location.hostname + ':81/stream';
    async function update(){
      try {
        const s = await (await fetch('/status',{cache:'no-store'})).json();
        document.getElementById('info').textContent =
          s.width+'x'+s.height+' '+s.mode+' '+s.fps.toFixed(1)+' fps';
      } catch (_) {}
    }
    update(); setInterval(update,2000);
  </script>
</body>
</html>
)HTML";

    set_no_cache_headers(request);
    httpd_resp_set_type(request, "text/html; charset=utf-8");
    return httpd_resp_send(request, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *request)
{
    static char response[320];
    static uint32_t previous_frames = 0;
    static uint32_t previous_ms = 0;
    uint32_t now_ms = millis();
    uint32_t elapsed_ms = now_ms - previous_ms;
    uint32_t frame_delta = total_frames - previous_frames;
    float fps = elapsed_ms > 0
        ? (1000.0f * static_cast<float>(frame_delta))
            / static_cast<float>(elapsed_ms)
        : 0.0f;

    previous_frames = total_frames;
    previous_ms = now_ms;

    snprintf(
        response,
        sizeof(response),
        "{\"pid\":%u,\"width\":%u,\"height\":%u,"
        "\"mode\":\"%s\",\"connected\":%s,\"fps\":%.2f,"
        "\"frames\":%u,\"bytes\":%u,\"errors\":%u}",
        runtime_camera_pid,
        runtime_width,
        runtime_height,
        runtime_native_jpeg ? "native-jpeg" : "software-jpeg",
        stream_connected ? "true" : "false",
        fps,
        total_frames,
        total_bytes,
        total_errors);

    set_no_cache_headers(request);
    httpd_resp_set_type(request, "application/json");
    return httpd_resp_send(request, response, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t stream_handler(httpd_req_t *request)
{
    if (stream_lock == nullptr
        || xSemaphoreTake(stream_lock, 0) != pdTRUE) {
        httpd_resp_set_status(request, "503 Busy");
        return httpd_resp_send(
            request,
            "Only one stream client is allowed",
            HTTPD_RESP_USE_STRLEN);
    }

    stream_connected = true;
    enable_low_latency_socket(request);
    set_no_cache_headers(request);
    httpd_resp_set_hdr(request, "X-Accel-Buffering", "no");
    esp_err_t result = httpd_resp_set_type(request, STREAM_CONTENT_TYPE);

    uint32_t sequence = 0;
    bool first_frame_reported = false;
    char part_header[128];
    jpeg_enc_handle_t jpeg_encoder = nullptr;
    uint8_t *jpeg_output = nullptr;
    uint8_t *aligned_input_copy = nullptr;
    uint8_t *send_staging = nullptr;
    // The full encoded frame lives in PSRAM. A small internal-RAM staging
    // buffer feeds the socket so lwIP never has to read a large PSRAM block.
    const size_t jpeg_output_capacity =
        static_cast<size_t>(runtime_width) * runtime_height * 2U;
    const size_t send_staging_capacity = 8U * 1024U;
    const size_t raw_input_capacity =
        static_cast<size_t>(runtime_width) * runtime_height * 2U;

    if (!runtime_native_jpeg) {
        jpeg_enc_config_t encoder_config = DEFAULT_JPEG_ENC_CONFIG();
        encoder_config.width = runtime_width;
        encoder_config.height = runtime_height;
        encoder_config.src_type = JPEG_PIXEL_FORMAT_YCbYCr;
        encoder_config.subsampling = JPEG_SUBSAMPLE_420;
        encoder_config.quality = SOFTWARE_JPEG_QUALITY;
        encoder_config.rotate = JPEG_ROTATE_0D;
        // The component's helper-task mode can deadlock when hosted by the
        // Arduino HTTP server task. The official mono-task YCbYCr benchmark is
        // already fast enough for this profile, so keep encoding synchronous.
        encoder_config.task_enable = false;
        encoder_config.hfm_task_priority = 13;
        encoder_config.hfm_task_core = 1;

        jpeg_error_t open_result =
            jpeg_enc_open(&encoder_config, &jpeg_encoder);
        if (open_result != JPEG_ERR_OK) {
            Serial.printf(
                "esp_new_jpeg open failed: %d\n",
                static_cast<int>(open_result));
            total_errors++;
            stream_connected = false;
            xSemaphoreGive(stream_lock);
            return ESP_FAIL;
        }

        jpeg_output = static_cast<uint8_t *>(heap_caps_aligned_alloc(
            16,
            jpeg_output_capacity,
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (jpeg_output == nullptr) {
            Serial.println("esp_new_jpeg PSRAM output allocation failed");
            jpeg_enc_close(jpeg_encoder);
            total_errors++;
            stream_connected = false;
            xSemaphoreGive(stream_lock);
            return ESP_ERR_NO_MEM;
        }
        send_staging = static_cast<uint8_t *>(heap_caps_malloc(
            send_staging_capacity,
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if (send_staging == nullptr) {
            Serial.println("Internal send staging allocation failed");
            heap_caps_free(jpeg_output);
            jpeg_enc_close(jpeg_encoder);
            total_errors++;
            stream_connected = false;
            xSemaphoreGive(stream_lock);
            return ESP_ERR_NO_MEM;
        }
    }

    while (result == ESP_OK) {
        int64_t capture_start = esp_timer_get_time();
        camera_fb_t *frame = esp_camera_fb_get();
        total_capture_us += static_cast<uint32_t>(
            esp_timer_get_time() - capture_start);
        if (frame == nullptr) {
            total_errors++;
            result = ESP_FAIL;
            break;
        }

        uint8_t *jpeg_buffer = frame->buf;
        size_t jpeg_length = frame->len;

        if (frame->format != PIXFORMAT_JPEG) {
            const uint8_t *encoder_input = frame->buf;
            if ((reinterpret_cast<uintptr_t>(encoder_input) & 0x0fU) != 0U) {
                if (aligned_input_copy == nullptr) {
                    aligned_input_copy =
                        static_cast<uint8_t *>(heap_caps_aligned_alloc(
                            16,
                            raw_input_capacity,
                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
                }
                if (aligned_input_copy == nullptr
                    || frame->len > raw_input_capacity) {
                    Serial.println("Aligned camera input allocation failed");
                    total_errors++;
                    esp_camera_fb_return(frame);
                    result = ESP_ERR_NO_MEM;
                    break;
                }
                int64_t copy_start = esp_timer_get_time();
                memcpy(aligned_input_copy, frame->buf, frame->len);
                total_copy_us += static_cast<uint32_t>(
                    esp_timer_get_time() - copy_start);
                encoder_input = aligned_input_copy;
            }

            int64_t encode_start = esp_timer_get_time();
            int encoded_length = 0;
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
                    "esp_new_jpeg encode failed: %d len=%d input_align=%u\n",
                    static_cast<int>(encode_result),
                    encoded_length,
                    static_cast<unsigned int>(
                        reinterpret_cast<uintptr_t>(encoder_input) & 0x0fU));
                total_errors++;
                esp_camera_fb_return(frame);
                result = ESP_FAIL;
                break;
            }
            jpeg_buffer = jpeg_output;
            jpeg_length = static_cast<size_t>(encoded_length);

            if (!first_frame_reported) {
                const bool valid_markers =
                    jpeg_length >= 4
                    && jpeg_buffer[0] == 0xff
                    && jpeg_buffer[1] == 0xd8
                    && jpeg_buffer[jpeg_length - 2] == 0xff
                    && jpeg_buffer[jpeg_length - 1] == 0xd9;
                const uint8_t head0 =
                    jpeg_length >= 1 ? jpeg_buffer[0] : 0;
                const uint8_t head1 =
                    jpeg_length >= 2 ? jpeg_buffer[1] : 0;
                const uint8_t tail0 =
                    jpeg_length >= 2 ? jpeg_buffer[jpeg_length - 2] : 0;
                const uint8_t tail1 =
                    jpeg_length >= 1 ? jpeg_buffer[jpeg_length - 1] : 0;
                Serial.printf(
                    "FIRST frame=%ux%u len=%u format=%u align=%u "
                    "jpeg=%u markers=%s head=%02x%02x tail=%02x%02x\n",
                    frame->width,
                    frame->height,
                    static_cast<unsigned int>(frame->len),
                    static_cast<unsigned int>(frame->format),
                    static_cast<unsigned int>(
                        reinterpret_cast<uintptr_t>(frame->buf) & 0x0fU),
                    static_cast<unsigned int>(jpeg_length),
                    valid_markers ? "valid" : "invalid",
                    head0,
                    head1,
                    tail0,
                    tail1);
                first_frame_reported = true;
            }
        }

        int header_length = snprintf(
            part_header,
            sizeof(part_header),
            STREAM_PART,
            static_cast<unsigned int>(jpeg_length),
            sequence++);

        int64_t send_start = esp_timer_get_time();
        result = httpd_resp_send_chunk(
            request,
            STREAM_BOUNDARY,
            strlen(STREAM_BOUNDARY));
        if (result == ESP_OK) {
            result = httpd_resp_send_chunk(
                request,
                part_header,
                header_length);
        }
        if (result == ESP_OK) {
            size_t offset = 0;
            while (result == ESP_OK && offset < jpeg_length) {
                size_t chunk_length = jpeg_length - offset;
                if (chunk_length > send_staging_capacity) {
                    chunk_length = send_staging_capacity;
                }
                memcpy(
                    send_staging,
                    jpeg_buffer + offset,
                    chunk_length);
                result = httpd_resp_send_chunk(
                    request,
                    reinterpret_cast<const char *>(send_staging),
                    chunk_length);
                offset += chunk_length;
            }
        }
        total_send_us += static_cast<uint32_t>(
            esp_timer_get_time() - send_start);

        esp_camera_fb_return(frame);

        if (result == ESP_OK) {
            total_frames++;
            total_bytes += static_cast<uint32_t>(jpeg_length);
        } else {
            total_errors++;
        }
        taskYIELD();
    }

    if (aligned_input_copy != nullptr) {
        heap_caps_free(aligned_input_copy);
    }
    if (jpeg_output != nullptr) {
        heap_caps_free(jpeg_output);
    }
    if (send_staging != nullptr) {
        heap_caps_free(send_staging);
    }
    if (jpeg_encoder != nullptr) {
        jpeg_enc_close(jpeg_encoder);
    }
    stream_connected = false;
    xSemaphoreGive(stream_lock);
    return result;
}

void start_camera_servers(
    uint16_t camera_pid,
    bool native_jpeg,
    uint16_t width,
    uint16_t height)
{
    runtime_camera_pid = camera_pid;
    runtime_native_jpeg = native_jpeg;
    runtime_width = width;
    runtime_height = height;

    stream_lock = xSemaphoreCreateMutex();

    httpd_uri_t root_uri = {};
    root_uri.uri = "/";
    root_uri.method = HTTP_GET;
    root_uri.handler = root_handler;

    httpd_uri_t status_uri = {};
    status_uri.uri = "/status";
    status_uri.method = HTTP_GET;
    status_uri.handler = status_handler;

    httpd_uri_t stream_uri = {};
    stream_uri.uri = "/stream";
    stream_uri.method = HTTP_GET;
    stream_uri.handler = stream_handler;

    httpd_config_t control_config = HTTPD_DEFAULT_CONFIG();
    control_config.server_port = 80;
    control_config.max_open_sockets = 4;
    control_config.lru_purge_enable = true;

    if (httpd_start(&control_httpd, &control_config) == ESP_OK) {
        httpd_register_uri_handler(control_httpd, &root_uri);
        httpd_register_uri_handler(control_httpd, &status_uri);
    } else {
        Serial.println("Control HTTP server failed");
    }

    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = 81;
    stream_config.ctrl_port = control_config.ctrl_port + 1;
    stream_config.max_open_sockets = 4;
    stream_config.lru_purge_enable = true;
    stream_config.send_wait_timeout = 2;

    if (httpd_start(&stream_httpd, &stream_config) == ESP_OK) {
        httpd_register_uri_handler(stream_httpd, &stream_uri);
    } else {
        Serial.println("Stream HTTP server failed");
    }
}

void print_stream_stats()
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
    uint32_t capture_us = total_capture_us;
    uint32_t copy_us = total_copy_us;
    uint32_t encode_us = total_encode_us;
    uint32_t send_us = total_send_us;
    uint32_t frame_delta = frames - previous_frames;
    uint32_t byte_delta = bytes - previous_bytes;
    uint32_t capture_delta = capture_us - previous_capture_us;
    uint32_t copy_delta = copy_us - previous_copy_us;
    uint32_t encode_delta = encode_us - previous_encode_us;
    uint32_t send_delta = send_us - previous_send_us;

    float fps = 1000.0f * static_cast<float>(frame_delta)
        / static_cast<float>(elapsed_ms);
    float megabits_per_second =
        8.0f * static_cast<float>(byte_delta)
        / (1000.0f * static_cast<float>(elapsed_ms));
    float average_encode_ms = frame_delta > 0
        ? static_cast<float>(encode_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    float average_capture_ms = frame_delta > 0
        ? static_cast<float>(capture_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    float average_copy_ms = frame_delta > 0
        ? static_cast<float>(copy_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;
    float average_send_ms = frame_delta > 0
        ? static_cast<float>(send_delta)
            / (1000.0f * static_cast<float>(frame_delta))
        : 0.0f;

    Serial.printf(
        "STREAM connected=%s fps=%.1f rate=%.2fMbit/s "
        "capture=%.1fms copy=%.1fms encode=%.1fms "
        "send=%.1fms errors=%u\n",
        stream_connected ? "yes" : "no",
        fps,
        megabits_per_second,
        average_capture_ms,
        average_copy_ms,
        average_encode_ms,
        average_send_ms,
        total_errors);

    previous_ms = now_ms;
    previous_frames = frames;
    previous_bytes = bytes;
    previous_capture_us = capture_us;
    previous_copy_us = copy_us;
    previous_encode_us = encode_us;
    previous_send_us = send_us;
}
