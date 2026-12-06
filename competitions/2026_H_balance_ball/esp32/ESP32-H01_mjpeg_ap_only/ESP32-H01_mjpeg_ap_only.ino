/*
 * ESP32-H01: image-transmission-only low-latency MJPEG candidate.
 *
 * Hardware target:
 *   Hiwonder ESP32S3-Cam module, ESP32-S3 rev 0.2, 8 MB quad flash,
 *   external PSRAM, OV2640 or GC2145 camera.
 *
 * This candidate does not perform recognition, emit coordinates, or control
 * any actuator. Runtime claims remain CANDIDATE until real-hardware testing.
 */

#include <Arduino.h>
#include <WiFi.h>
#include "esp_camera.h"
#include "esp_wifi.h"
#include "camera_pins.h"

// Direct-AP receiver settings.
static const char AP_SSID[] = "ESP32-H-VIDEO";
static const char AP_PASSWORD[] = "CHANGE_ME_PASSWORD";
static const uint8_t AP_CHANNEL = 6;

// Start with the latency-first profile. VGA is a later clarity A/B test.
static const bool LOW_LATENCY_PROFILE = true;
static const framesize_t STREAM_FRAME_SIZE =
    LOW_LATENCY_PROFILE ? FRAMESIZE_QVGA : FRAMESIZE_VGA;
static const uint16_t STREAM_WIDTH = LOW_LATENCY_PROFILE ? 320 : 640;
static const uint16_t STREAM_HEIGHT = LOW_LATENCY_PROFILE ? 240 : 480;

// The vendor examples use 15 MHz with this camera bus.
static const uint32_t CAMERA_XCLK_HZ = 15000000;
static const uint8_t NATIVE_JPEG_QUALITY = 16;
static const int CAMERA_VFLIP = 1;
static const int CAMERA_HMIRROR = 0;

static uint16_t detected_camera_pid = 0;
static bool native_jpeg_stream = false;

void start_camera_servers(
    uint16_t camera_pid,
    bool native_jpeg,
    uint16_t width,
    uint16_t height);
void print_stream_stats();

static const char *camera_name(uint16_t pid)
{
    switch (pid) {
    case OV2640_PID:
        return "OV2640";
    case OV3660_PID:
        return "OV3660";
    case OV5640_PID:
        return "OV5640";
    case NT99141_PID:
        return "NT99141";
    case GC2145_PID:
        return "GC2145";
    case GC032A_PID:
        return "GC032A";
    case GC0308_PID:
        return "GC0308";
    default:
        return "UNKNOWN";
    }
}

static bool sensor_has_native_jpeg(uint16_t pid)
{
    return pid == OV2640_PID
        || pid == OV3660_PID
        || pid == OV5640_PID
        || pid == NT99141_PID;
}

static camera_config_t make_camera_config(
    pixformat_t pixel_format,
    framesize_t frame_size,
    size_t frame_buffer_count,
    camera_grab_mode_t grab_mode)
{
    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = CAMERA_XCLK_HZ;
    config.frame_size = frame_size;
    config.pixel_format = pixel_format;
    config.grab_mode = grab_mode;
    config.fb_location =
        psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    config.jpeg_quality = NATIVE_JPEG_QUALITY;
    config.fb_count = frame_buffer_count;
    return config;
}

static bool probe_camera_sensor()
{
    camera_config_t probe_config = make_camera_config(
        PIXFORMAT_RGB565,
        FRAMESIZE_QVGA,
        1,
        CAMERA_GRAB_WHEN_EMPTY);

    esp_err_t result = esp_camera_init(&probe_config);
    if (result != ESP_OK) {
        Serial.printf("Camera probe failed: 0x%04x\n", result);
        return false;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor == nullptr) {
        Serial.println("Camera probe returned no sensor");
        esp_camera_deinit();
        return false;
    }

    detected_camera_pid = sensor->id.PID;
    Serial.printf(
        "Detected camera: %s PID=0x%04x\n",
        camera_name(detected_camera_pid),
        detected_camera_pid);

    esp_camera_deinit();
    delay(100);
    return true;
}

static bool initialize_stream_camera()
{
    native_jpeg_stream = sensor_has_native_jpeg(detected_camera_pid);

    camera_config_t stream_config = make_camera_config(
        native_jpeg_stream ? PIXFORMAT_JPEG : PIXFORMAT_RGB565,
        STREAM_FRAME_SIZE,
        native_jpeg_stream && psramFound() ? 2 : 1,
        native_jpeg_stream && psramFound()
            ? CAMERA_GRAB_LATEST
            : CAMERA_GRAB_WHEN_EMPTY);

    esp_err_t result = esp_camera_init(&stream_config);
    if (result != ESP_OK && native_jpeg_stream) {
        Serial.printf(
            "Native JPEG init failed: 0x%04x; trying RGB565 software JPEG\n",
            result);
        esp_camera_deinit();
        delay(100);
        native_jpeg_stream = false;
        stream_config = make_camera_config(
            PIXFORMAT_RGB565,
            STREAM_FRAME_SIZE,
            1,
            CAMERA_GRAB_WHEN_EMPTY);
        result = esp_camera_init(&stream_config);
    }

    if (result != ESP_OK) {
        Serial.printf("Stream camera init failed: 0x%04x\n", result);
        return false;
    }

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != nullptr) {
        sensor->set_framesize(sensor, STREAM_FRAME_SIZE);
        sensor->set_vflip(sensor, CAMERA_VFLIP);
        sensor->set_hmirror(sensor, CAMERA_HMIRROR);
    }

    Serial.printf(
        "Camera mode: %ux%u %s fb=%u PSRAM=%s\n",
        STREAM_WIDTH,
        STREAM_HEIGHT,
        native_jpeg_stream ? "native-JPEG" : "RGB565-to-JPEG",
        native_jpeg_stream && psramFound() ? 2U : 1U,
        psramFound() ? "yes" : "no");
    return true;
}

static bool start_access_point()
{
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);

    IPAddress local_ip(192, 168, 5, 1);
    IPAddress gateway(192, 168, 5, 1);
    IPAddress subnet(255, 255, 255, 0);
    if (!WiFi.softAPConfig(local_ip, gateway, subnet)) {
        Serial.println("softAPConfig failed");
        return false;
    }

    if (!WiFi.softAP(AP_SSID, AP_PASSWORD, AP_CHANNEL, false, 1)) {
        Serial.println("softAP start failed");
        return false;
    }

    // Station sleep is irrelevant in AP-only mode, but explicitly keep the
    // radio awake if the framework enables a mixed-mode station internally.
    esp_wifi_set_ps(WIFI_PS_NONE);

    Serial.printf("Wi-Fi AP: %s\n", AP_SSID);
    Serial.printf("Wi-Fi password: %s\n", AP_PASSWORD);
    Serial.printf("Control page: http://%s/\n", WiFi.softAPIP().toString().c_str());
    Serial.printf(
        "Direct stream: http://%s:81/stream\n",
        WiFi.softAPIP().toString().c_str());
    return true;
}

void setup()
{
    Serial.begin(115200);
    Serial.setDebugOutput(false);
    delay(800);
    Serial.println();
    Serial.println("ESP32-H01 MJPEG AP-ONLY CANDIDATE");
    Serial.printf(
        "Chip rev=%u flash=%uMB PSRAM=%uMB\n",
        ESP.getChipRevision(),
        ESP.getFlashChipSize() / (1024U * 1024U),
        ESP.getPsramSize() / (1024U * 1024U));

    if (!psramFound()) {
        Serial.println("WARNING: PSRAM not detected; streaming may be unstable");
    }

    if (!probe_camera_sensor()) {
        Serial.println("STOP: camera probe failed");
        return;
    }
    if (!initialize_stream_camera()) {
        Serial.println("STOP: camera stream init failed");
        return;
    }
    if (!start_access_point()) {
        Serial.println("STOP: Wi-Fi AP failed");
        return;
    }

    start_camera_servers(
        detected_camera_pid,
        native_jpeg_stream,
        STREAM_WIDTH,
        STREAM_HEIGHT);
    Serial.println("ESP32-H01 READY");
}

void loop()
{
    print_stream_stats();
    delay(250);
}

