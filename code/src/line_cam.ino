#include <Arduino.h>
#include "esp_camera.h"
#include "config.h"
#include "line_detect.h"

static const int CAM_PIN_PWDN = 32;
static const int CAM_PIN_RESET = -1;
static const int CAM_PIN_XCLK = 0;
static const int CAM_PIN_SIOD = 26;
static const int CAM_PIN_SIOC = 27;
static const int CAM_PIN_Y9 = 35;
static const int CAM_PIN_Y8 = 34;
static const int CAM_PIN_Y7 = 39;
static const int CAM_PIN_Y6 = 36;
static const int CAM_PIN_Y5 = 21;
static const int CAM_PIN_Y4 = 19;
static const int CAM_PIN_Y3 = 18;
static const int CAM_PIN_Y2 = 5;
static const int CAM_PIN_VSYNC = 25;
static const int CAM_PIN_HREF = 23;
static const int CAM_PIN_PCLK = 22;
static const int CAM_PIN_UART_TX = 14;

static const uint32_t CAM_XCLK_HZ = 20000000;
static const uint32_t CAM_RETRY_MS = 2000;

static const LineDetectConfig DETECT = {
    LINE_ADAPTIVE,
    LINE_THRESHOLD,
    LINE_DARK,
    LINE_MIN_CONTRAST,
    LINE_NEAR_ROWS,
    LINE_FAR_ROWS,
    LINE_FAR_IS_TOP,
    LINE_MIN_ROWS,
    LINE_MIN_RUN_PX,
    LINE_MAX_RUN_PX,
};

bool camOk = false;
uint32_t lastCamTryMs = 0;
uint32_t lastFrameMs = 0;
uint32_t debugStampMs = 0;
uint32_t frameCount = 0;
uint32_t lostCount = 0;
uint32_t faultCount = 0;
LineResult lastResult = {};

bool initCamera() {
    camera_config_t cam = {};
    cam.pin_pwdn = CAM_PIN_PWDN;
    cam.pin_reset = CAM_PIN_RESET;
    cam.pin_xclk = CAM_PIN_XCLK;
    cam.pin_sccb_sda = CAM_PIN_SIOD;
    cam.pin_sccb_scl = CAM_PIN_SIOC;
    cam.pin_d7 = CAM_PIN_Y9;
    cam.pin_d6 = CAM_PIN_Y8;
    cam.pin_d5 = CAM_PIN_Y7;
    cam.pin_d4 = CAM_PIN_Y6;
    cam.pin_d3 = CAM_PIN_Y5;
    cam.pin_d2 = CAM_PIN_Y4;
    cam.pin_d1 = CAM_PIN_Y3;
    cam.pin_d0 = CAM_PIN_Y2;
    cam.pin_vsync = CAM_PIN_VSYNC;
    cam.pin_href = CAM_PIN_HREF;
    cam.pin_pclk = CAM_PIN_PCLK;
    cam.xclk_freq_hz = CAM_XCLK_HZ;
    cam.ledc_timer = LEDC_TIMER_0;
    cam.ledc_channel = LEDC_CHANNEL_0;
    cam.pixel_format = PIXFORMAT_GRAYSCALE;
    cam.frame_size = FRAMESIZE_QQVGA;
    cam.jpeg_quality = 12;
    cam.fb_count = psramFound() ? 2 : 1;
    cam.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    cam.grab_mode = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&cam);
    if (err != ESP_OK) {
        Serial.printf("camera init failed 0x%x\n", static_cast<unsigned>(err));
        return false;
    }
    Serial.println("camera ok");
    return true;
}

void sendPacket(const LineResult& res) {
    char out[24];
    int n = formatLinePacket(res, out, sizeof(out));
    if (n > 0 && static_cast<size_t>(n) < sizeof(out)) {
        Serial2.write(reinterpret_cast<const uint8_t*>(out), static_cast<size_t>(n));
    }
}

void sendNoCam() {
    Serial2.write(reinterpret_cast<const uint8_t*>("NOCAM\n"), 6);
    faultCount++;
}

uint8_t pixMin = 0;
uint8_t pixMax = 0;
uint8_t pixMean = 0;
uint32_t flatSinceMs = 0;

void frameStats(const uint8_t* p, size_t n) {
    uint8_t lo = 255;
    uint8_t hi = 0;
    uint32_t sum = 0;
    for (size_t i = 0; i < n; i++) {
        uint8_t v = p[i];
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
        sum += v;
    }
    pixMin = lo;
    pixMax = hi;
    pixMean = n > 0 ? static_cast<uint8_t>(sum / n) : 0;
}

void processFrame(camera_fb_t* fb) {
    size_t need = fb->width * fb->height;
    if (fb->buf == nullptr || fb->format != PIXFORMAT_GRAYSCALE || fb->len < need) {
        sendNoCam();
        return;
    }
    frameStats(fb->buf, need);
    LineResult res = detectLine(fb->buf, static_cast<int>(fb->width), static_cast<int>(fb->height),
                                static_cast<int>(fb->width), DETECT, &lastResult);
    lastResult = res;
    if (lineResultLost(res)) {
        lostCount++;
    }
    sendPacket(res);
}

void printDebug(uint32_t now) {
    if ((now - debugStampMs) < DEBUG_PRINT_MS) {
        return;
    }
    char nearText[8];
    char farText[8];
    snprintf(nearText, sizeof(nearText), "%d", static_cast<int>(lastResult.nearBand.error));
    snprintf(farText, sizeof(farText), "%d", static_cast<int>(lastResult.farBand.error));
    Serial.printf("fps=%lu lost=%lu nocam=%lu cam=%s thr=%u contrast=%u%s near=%s(%u rows, w=%u) "
                  "far=%s(%u rows, w=%u) pix min=%u mean=%u max=%u\n",
                  static_cast<unsigned long>(frameCount),
                  static_cast<unsigned long>(lostCount),
                  static_cast<unsigned long>(faultCount),
                  camOk ? "ok" : "FAIL",
                  static_cast<unsigned>(lastResult.threshold),
                  static_cast<unsigned>(lastResult.contrast),
                  lastResult.contrastOk ? "" : "(low)",
                  lastResult.nearBand.ok ? nearText : "-",
                  static_cast<unsigned>(lastResult.nearBand.rows),
                  static_cast<unsigned>(lastResult.nearBand.width),
                  lastResult.farBand.ok ? farText : "-",
                  static_cast<unsigned>(lastResult.farBand.rows),
                  static_cast<unsigned>(lastResult.farBand.width),
                  static_cast<unsigned>(pixMin), static_cast<unsigned>(pixMean), static_cast<unsigned>(pixMax));
    frameCount = 0;
    lostCount = 0;
    faultCount = 0;
    debugStampMs = now;
}

void setup() {
    Serial.begin(USB_BAUD);

    pinMode(CAM_PIN_UART_TX, OUTPUT);
    digitalWrite(CAM_PIN_UART_TX, HIGH);
    Serial2.begin(LINK_BAUD, SERIAL_8N1, -1, CAM_PIN_UART_TX);

    camOk = initCamera();
    lastCamTryMs = millis();
    debugStampMs = millis();
}

void restartIfFlat(uint32_t now) {
    if ((pixMax - pixMin) > FLAT_SPREAD) {
        flatSinceMs = 0;
        return;
    }
    if (flatSinceMs == 0) {
        flatSinceMs = now;
        return;
    }
    if ((now - flatSinceMs) < FLAT_RESTART_MS) {
        return;
    }
    flatSinceMs = 0;
    Serial.printf("flat picture (min=%u max=%u): restarting the camera\n", static_cast<unsigned>(pixMin),
                  static_cast<unsigned>(pixMax));
    Serial2.write(reinterpret_cast<const uint8_t*>("LOST\n"), 5);
    esp_camera_deinit();
    camOk = initCamera();
    lastCamTryMs = millis();
    Serial2.write(reinterpret_cast<const uint8_t*>("LOST\n"), 5);
}

void loop() {
    uint32_t now = millis();
    if (lastFrameMs != 0 && (now - lastFrameMs) < LINE_FRAME_MS) {
        return;
    }
    lastFrameMs = now;

    if (!camOk) {
        sendNoCam();
        lastResult = LineResult{};
        if ((now - lastCamTryMs) >= CAM_RETRY_MS) {
            lastCamTryMs = now;
            esp_camera_deinit();
            camOk = initCamera();
        }
    } else {
        camera_fb_t* fb = esp_camera_fb_get();
        if (fb == nullptr) {
            sendNoCam();
            lastResult = LineResult{};
        } else {
            processFrame(fb);
            esp_camera_fb_return(fb);
            restartIfFlat(now);
        }
    }

    frameCount++;
    printDebug(now);
}
