#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_camera.h>
#include <esp_now.h>
#include <cstdio>
#include <cstring>

#include "camera_frame.h"
#include "config.h"
#include "remote_link.h"
#include "secrets.h"

static const uint16_t BEACON_LOCAL_PORT = 4213;
static const uint32_t STA_RETRY_MS = 10000;
static const size_t HTTP_LINE_MAX = 160;
static const uint32_t CAM_RETRY_MS = 3000;

bool camOk = false;
bool useAp = false;
bool linkAnnounced = false;
uint32_t lastBeaconMs = 0;
uint32_t lastStaKickMs = 0;
uint32_t lastCamTryMs = 0;
uint8_t camFails = 0;
static const uint8_t CAM_FAILS_RESTART = 3;

void updateWifiLink();
void retryCameraIfDue();

WiFiUDP udp;
WiFiServer server(STREAM_PORT);

bool wifiReady()
{
    if (useAp)
    {
        return WiFi.softAPIP() != IPAddress(0, 0, 0, 0);
    }
    return WiFi.status() == WL_CONNECTED && WiFi.localIP() != IPAddress(0, 0, 0, 0);
}

IPAddress activeIp()
{
    if (useAp)
    {
        return WiFi.softAPIP();
    }
    return WiFi.localIP();
}

void formatIp(const IPAddress &ip, char *out, size_t outLen)
{
    snprintf(out, outLen, "%u.%u.%u.%u",
             static_cast<unsigned>(ip[0]),
             static_cast<unsigned>(ip[1]),
             static_cast<unsigned>(ip[2]),
             static_cast<unsigned>(ip[3]));
}

void printUrls()
{
    char ip[16];
    formatIp(activeIp(), ip, sizeof(ip));
    Serial.printf("http://%s:%u/stream\n", ip, static_cast<unsigned>(STREAM_PORT));
    Serial.printf("http://%s:%u/jpg\n", ip, static_cast<unsigned>(STREAM_PORT));
}

void sendBeacon()
{
    if (!wifiReady())
    {
        return;
    }
    char ip[16];
    formatIp(activeIp(), ip, sizeof(ip));
    char msg[96];
    int msgLen = snprintf(msg, sizeof(msg), "STREAM:http://%s:%u/stream\n", ip,
                          static_cast<unsigned>(STREAM_PORT));
    if (msgLen <= 0 || static_cast<size_t>(msgLen) >= sizeof(msg))
    {
        return;
    }
    if (udp.beginPacket(IPAddress(255, 255, 255, 255), BEACON_PORT) == 0)
    {
        return;
    }
    size_t wrote = udp.write(reinterpret_cast<const uint8_t *>(msg), static_cast<size_t>(msgLen));
    if (wrote != static_cast<size_t>(msgLen))
    {
        (void)udp.endPacket();
        return;
    }
    (void)udp.endPacket();
}

void sendBeaconIfDue()
{
    uint32_t now = millis();
    if (wifiReady() && (now - lastBeaconMs) >= BEACON_MS)
    {
        sendBeacon();
        lastBeaconMs = now;
    }
}

bool writeAll(WiFiClient &client, const uint8_t *data, size_t len)
{
    size_t sent = 0;
    uint32_t progressMs = millis();
    while (sent < len)
    {
        sendBeaconIfDue();
        size_t wrote = client.write(data + sent, len - sent);
        if (wrote > 0)
        {
            sent += wrote;
            progressMs = millis();
            continue;
        }
        if (!client.connected())
        {
            return false;
        }
        if ((millis() - progressMs) >= WRITE_STALL_MS)
        {
            return false;
        }
        yield();
    }
    return true;
}

bool writeText(WiFiClient &client, const char *text)
{
    return writeAll(client, reinterpret_cast<const uint8_t *>(text), strlen(text));
}

void serveStatus(WiFiClient &client, int code, const char *reason)
{
    char hdr[96];
    int hdrLen = snprintf(hdr, sizeof(hdr),
                          "HTTP/1.1 %d %s\r\nConnection: close\r\nContent-Length: 0\r\n\r\n",
                          code, reason);
    if (hdrLen > 0 && static_cast<size_t>(hdrLen) < sizeof(hdr))
    {
        (void)writeText(client, hdr);
    }
    client.stop();
}

bool readRequest(WiFiClient &client, char *req, size_t reqCap)
{
    uint32_t startMs = millis();
    size_t used = 0;
    bool firstLine = true;
    bool lineHasChar = false;
    while ((millis() - startMs) < HTTP_WAIT_MS)
    {
        if (client.available() == 0)
        {
            if (!client.connected())
            {
                break;
            }
            yield();
            continue;
        }
        int raw = client.read();
        if (raw < 0)
        {
            yield();
            continue;
        }
        char ch = static_cast<char>(raw);
        if (ch == '\r')
        {
            continue;
        }
        if (ch == '\n')
        {
            if (firstLine)
            {
                firstLine = false;
                lineHasChar = false;
                continue;
            }
            if (!lineHasChar)
            {
                req[used] = '\0';
                return used > 0;
            }
            lineHasChar = false;
            continue;
        }
        if (firstLine)
        {
            if (used + 1 < reqCap)
            {
                req[used] = ch;
                used++;
            }
        }
        else
        {
            lineHasChar = true;
        }
    }
    req[used] = '\0';
    return false;
}

bool requestIs(const char *req, const char *path)
{
    if (strncmp(req, "GET ", 4) != 0)
    {
        return false;
    }
    const char *at = req + 4;
    size_t len = strlen(path);
    if (strncmp(at, path, len) != 0)
    {
        return false;
    }
    char tail = at[len];
    return tail == ' ' || tail == '\0';
}

void serveRoot(WiFiClient &client)
{
    char ip[16];
    formatIp(activeIp(), ip, sizeof(ip));
    char body[64];
    int bodyLen = snprintf(body, sizeof(body), "http://%s:%u/stream\n", ip,
                           static_cast<unsigned>(STREAM_PORT));
    if (bodyLen <= 0 || static_cast<size_t>(bodyLen) >= sizeof(body))
    {
        client.stop();
        return;
    }
    char hdr[128];
    int hdrLen = snprintf(
        hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: %d\r\nConnection: close\r\n\r\n",
        bodyLen);
    if (hdrLen > 0 && static_cast<size_t>(hdrLen) < sizeof(hdr))
    {
        (void)writeText(client, hdr);
        (void)writeAll(client, reinterpret_cast<const uint8_t *>(body), static_cast<size_t>(bodyLen));
    }
    client.stop();
}

void noteFrame(bool ok)
{
    if (ok)
    {
        if (camFails >= CAM_FAILS_RESTART)
        {
            Serial.println("frames back");
        }
        camFails = 0;
        return;
    }
    if (camFails < 255)
    {
        camFails++;
    }
    Serial.printf("no frame (%u in a row)\n", static_cast<unsigned>(camFails));
    if (camFails == CAM_FAILS_RESTART)
    {
        Serial.println("camera gives no frames: restarting it");
        camOk = false;
        lastCamTryMs = millis() - CAM_RETRY_MS;
    }
}

bool frameOk(const camera_fb_t *fb)
{
    return fb != nullptr && fb->buf != nullptr && fb->len != 0 && fb->format == PIXFORMAT_JPEG;
}

void testFrame(const char *tag)
{
    if (!camOk)
    {
        Serial.printf("frame test %s: camera not ready\n", tag);
        return;
    }
    auto fb = grabCameraFrame();
    if (frameOk(fb.get()))
    {
        Serial.printf("frame test %s: ok %ux%u %u bytes\n", tag, static_cast<unsigned>(fb->width),
                      static_cast<unsigned>(fb->height), static_cast<unsigned>(fb->len));
    }
    else
    {
        Serial.printf("frame test %s: FAILED\n", tag);
    }
}

void serveJpeg(WiFiClient &client)
{
    if (!camOk)
    {
        serveStatus(client, 503, "Service Unavailable");
        return;
    }
    auto fb = grabCameraFrame();
    noteFrame(frameOk(fb.get()));
    if (!frameOk(fb.get()))
    {
        fb.reset();
        serveStatus(client, 503, "Service Unavailable");
        return;
    }
    char hdr[160];
    int hdrLen = snprintf(
        hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\nConnection: close\r\n\r\n",
        static_cast<unsigned>(fb->len));
    if (hdrLen > 0 && static_cast<size_t>(hdrLen) < sizeof(hdr))
    {
        (void)writeText(client, hdr);
        (void)writeAll(client, fb->buf, fb->len);
    }
    fb.reset();
    client.stop();
}

void pollRobotFlash();

void serveStream(WiFiClient &client)
{
    static const char kHdr[] =
        "HTTP/1.1 200 OK\r\n"
        "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
        "\r\n";
    if (!writeText(client, kHdr))
    {
        client.stop();
        return;
    }
    while (client.connected())
    {
        sendBeaconIfDue();
        pollRobotFlash();
        updateWifiLink();
        if (!camOk)
        {
            retryCameraIfDue();
            yield();
            continue;
        }
        auto fb = grabCameraFrame();
        noteFrame(frameOk(fb.get()));
        if (!frameOk(fb.get()))
        {
            fb.reset();
            yield();
            continue;
        }
        char part[128];
        int partLen = snprintf(
            part, sizeof(part),
            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
            static_cast<unsigned>(fb->len));
        if (partLen <= 0 || static_cast<size_t>(partLen) >= sizeof(part))
        {
            fb.reset();
            break;
        }
        bool ok = writeText(client, part) && writeAll(client, fb->buf, fb->len) &&
                  writeText(client, "\r\n");
        fb.reset();
        if (!ok)
        {
            break;
        }
        yield();
    }
    client.stop();
}

void handleClient(WiFiClient &client)
{
    char req[HTTP_LINE_MAX + 1];
    if (!readRequest(client, req, sizeof(req)))
    {
        client.stop();
        return;
    }
    if (requestIs(req, "/stream"))
    {
        serveStream(client);
        return;
    }
    if (requestIs(req, "/jpg"))
    {
        serveJpeg(client);
        return;
    }
    if (requestIs(req, "/"))
    {
        serveRoot(client);
        return;
    }
    serveStatus(client, 404, "Not Found");
}

void startSta()
{
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.setHostname("sledynamics-markers");
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    lastStaKickMs = millis();
    Serial.printf("joining %s\n", WIFI_SSID);
}

void startAp()
{
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(MARKER_AP_SSID, MARKER_AP_PASS))
    {
        Serial.println("AP start failed");
        useAp = false;
        return;
    }
    useAp = true;
    Serial.println("AP started (bench mode, the robot is not on this network)");
}

void updateWifiLink()
{
    bool ready = wifiReady();
    if (ready && !linkAnnounced)
    {
        linkAnnounced = true;
        printUrls();
        lastBeaconMs = millis() - BEACON_MS;
    }
    else if (!ready && linkAnnounced)
    {
        linkAnnounced = false;
        Serial.println("wifi down, retrying");
    }
    if (!useAp && !ready && (millis() - lastStaKickMs) >= STA_RETRY_MS)
    {
        lastStaKickMs = millis();
        WiFi.reconnect();
    }
}

void setupCamera()
{
    const bool havePsram = psramFound();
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
    cam.pixel_format = PIXFORMAT_JPEG;
    cam.frame_size = havePsram ? FRAMESIZE_VGA : FRAMESIZE_QVGA;
    cam.jpeg_quality = JPEG_QUALITY;
    cam.fb_count = havePsram ? 2 : 1;
    cam.fb_location = havePsram ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    cam.grab_mode = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&cam);
    if (err != ESP_OK)
    {
        Serial.printf("camera init failed 0x%x\n", static_cast<unsigned>(err));
        camOk = false;
        return;
    }
    camOk = true;
}

void retryCameraIfDue()
{
    if (camOk || (millis() - lastCamTryMs) < CAM_RETRY_MS)
    {
        return;
    }
    lastCamTryMs = millis();
    esp_camera_deinit();
    setupCamera();
    Serial.println(camOk ? "camera ok" : "camera retry failed");
    camFails = 0;
    testFrame("retry");
}

bool flashReady = false;
bool flashLit = false;
bool espnowOk = false;

portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t rxBuf[remote_link::MAX_LEN];
volatile size_t rxLen = 0;
volatile bool rxReady = false;

void setFlash(bool on)
{
    flashLit = on;
    if (flashReady)
    {
        uint32_t duty = FLASH_DUTY >= 255 ? 256u : FLASH_DUTY;
        ledcWrite(FLASH_LED, on ? duty : 0);
    }
    else
    {
        digitalWrite(FLASH_LED, on ? HIGH : LOW);
    }
    Serial.printf("flash %s\n", on ? "on" : "off");
}

void setupFlash()
{
    flashReady = ledcAttachChannel(FLASH_LED, FLASH_PWM_HZ, 8, FLASH_LEDC_CHANNEL);
    if (!flashReady)
    {
        Serial.println("flash PWM failed, on/off only");
        pinMode(FLASH_LED, OUTPUT);
    }
    setFlash(FLASH_AT_BOOT);
}

void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len)
{
    (void)info;
    if (data == nullptr || len <= 0 || static_cast<size_t>(len) > remote_link::MAX_LEN ||
        !remote_link::checkHeader(data, static_cast<size_t>(len), remote_link::TYPE_STATUS, REMOTE_GROUP,
                                  remote_link::STATUS_LEN))
    {
        return;
    }
    portENTER_CRITICAL(&rxMux);
    memcpy(rxBuf, data, static_cast<size_t>(len));
    rxLen = static_cast<size_t>(len);
    rxReady = true;
    portEXIT_CRITICAL(&rxMux);
}

void setupEspNow()
{
    if (esp_now_init() != ESP_OK)
    {
        Serial.println("ESP-NOW init failed: flash stays as it is");
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);
    espnowOk = true;
    Serial.println("ESP-NOW: flash follows the robot");
}

void pollRobotFlash()
{
    if (!espnowOk)
    {
        return;
    }
    uint8_t buf[remote_link::MAX_LEN];
    size_t len = 0;
    portENTER_CRITICAL(&rxMux);
    bool ready = rxReady;
    if (ready)
    {
        len = rxLen;
        memcpy(buf, rxBuf, len);
        rxReady = false;
    }
    portEXIT_CRITICAL(&rxMux);
    if (!ready)
    {
        return;
    }
    remote_link::Status st;
    if (!remote_link::decodeStatus(buf, len, REMOTE_GROUP, &st))
    {
        return;
    }
    bool want = (st.flags2 & remote_link::STATUS2_FLASH) != 0;
    if (want != flashLit)
    {
        setFlash(want);
    }
}

void setup()
{
    Serial.begin(SERIAL_BAUD);

    pinMode(FLASH_LED, OUTPUT);
    digitalWrite(FLASH_LED, LOW);

    setupCamera();
    Serial.println(camOk ? "camera ok" : "camera init failed, will retry");
    testFrame("boot");
    setupFlash();
    testFrame("after flash");

    if (WIFI_SSID[0] != 0)
    {
        startSta();
    }
    else
    {
        startAp();
    }

    setupEspNow();

    if (!udp.begin(BEACON_LOCAL_PORT))
    {
        Serial.println("udp begin failed");
    }
    server.begin();
    testFrame("after wifi");
}

void loop()
{
    updateWifiLink();
    pollRobotFlash();
    retryCameraIfDue();
    sendBeaconIfDue();

    WiFiClient client = server.accept();
    if (!client)
    {
        yield();
        return;
    }
    handleClient(client);
}
