#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include "config.h"
#include "remote_link.h"
#include "oled.h"

struct Button {
    uint8_t pin;
    bool analog;
    bool stable;
    bool lastRaw;
    uint32_t changedMs;
    uint32_t pressedMs;
    bool longDone;
};

struct ButtonEvents {
    bool press;
    bool shortRelease;
    bool longPress;
};

struct StickCal {
    float centerMv;
};

enum class LinkState : uint8_t { Searching, Linked };

enum class Page : uint8_t { Drive, Robot, Link, Remote, Count };

Button btnMode = {PIN_BTN_MODE, false, false, false, 0, 0, false};
Button btnStop = {PIN_BTN_STOP, false, false, false, 0, 0, false};
Button btnCont = {PIN_BTN_CONT, false, false, false, 0, 0, false};
Button btnFast = {PIN_BTN_FAST, false, false, false, 0, 0, false};
Button btnArc = {PIN_ARC_SW, true, false, false, 0, 0, false};

StickCal calThrottle = {1200.0f};
StickCal calTurn = {1200.0f};
int8_t throttlePct = 0;
int8_t turnPct = 0;
float throttleMv = 0.0f;
float turnMv = 0.0f;

remote_link::Control control = {};
uint8_t speedLvl = 0;
bool arcArmed = false;
uint32_t lastControlMs = 0;

oled::Display display;
uint32_t lastUiMs = 0;
Page page = Page::Drive;
bool pageChanged = true;

Preferences prefs;
const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool espnowOk = false;

LinkState linkState = LinkState::Searching;
uint8_t channel = 1;
uint8_t savedChannel = 1;
uint8_t scanOrder[16];
uint8_t scanCount = 0;
uint8_t scanPos = 0;
uint32_t channelSinceMs = 0;
uint32_t lastStatusMs = 0;
remote_link::Status robot = {};
bool robotSeen = false;
int8_t robotRssi = 0;
uint16_t linkLosses = 0;
uint16_t statusInWindow = 0;
uint16_t statusPerSec = 0;
uint32_t statusWindowMs = 0;

portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t rxBuf[remote_link::MAX_LEN];
volatile size_t rxLen = 0;
volatile bool rxReady = false;
volatile int8_t rxRssi = 0;

float vbatMv = 0.0f;
float vbatRawMv = 0.0f;
uint32_t lastVbatMs = 0;
uint32_t lastVbatLogMs = 0;
uint32_t lowSinceMs = 0;

bool onUsb() {
    return vbatMv < VBAT_USB_MV;
}

bool buttonRaw(const Button& b) {
    return b.analog ? (analogReadMilliVolts(b.pin) < SW_PRESSED_MV) : (digitalRead(b.pin) == LOW);
}

ButtonEvents pollButton(Button* b, uint32_t now) {
    ButtonEvents ev{false, false, false};
    bool raw = buttonRaw(*b);
    if (raw != b->lastRaw) {
        b->lastRaw = raw;
        b->changedMs = now;
    }
    if (raw != b->stable && (now - b->changedMs) >= DEBOUNCE_MS) {
        b->stable = raw;
        if (raw) {
            ev.press = true;
            b->pressedMs = now;
            b->longDone = false;
        } else if (!b->longDone) {
            ev.shortRelease = true;
        }
    }
    if (b->stable && !b->longDone && (now - b->pressedMs) >= LONG_PRESS_MS) {
        b->longDone = true;
        ev.longPress = true;
    }
    return ev;
}

float readMv(uint8_t pin, int samples) {
    uint32_t sum = 0;
    for (int i = 0; i < samples; i++) {
        sum += analogReadMilliVolts(pin);
    }
    return static_cast<float>(sum) / static_cast<float>(samples);
}

int8_t stickPercent(float mv, const StickCal& cal, bool invert) {
    float span = cal.centerMv * STICK_FULL;
    if (span < 100.0f) {
        return 0;
    }
    float d = (mv - cal.centerMv) / span;
    if (d > 1.0f) {
        d = 1.0f;
    } else if (d < -1.0f) {
        d = -1.0f;
    }
    float dz = STICK_DEADZONE_PCT / 100.0f;
    float a = fabsf(d);
    if (a <= dz) {
        return 0;
    }
    a = (a - dz) / (1.0f - dz);
    a = (1.0f - STICK_EXPO) * a + STICK_EXPO * a * a * a;
    int v = static_cast<int>(lroundf(a * 100.0f));
    if (d < 0) {
        v = -v;
    }
    if (invert) {
        v = -v;
    }
    return static_cast<int8_t>(v);
}

void readSticks() {
    throttleMv = readMv(PIN_L_Y, 4);
    turnMv = readMv(PIN_R_X, 4);
    throttlePct = stickPercent(throttleMv, calThrottle, THROTTLE_INVERT);
    turnPct = stickPercent(turnMv, calTurn, TURN_INVERT);
}

void calibrateSticks() {
    calThrottle.centerMv = readMv(PIN_L_Y, STICK_CAL_SAMPLES);
    calTurn.centerMv = readMv(PIN_R_X, STICK_CAL_SAMPLES);
    Serial.printf("stick centers: throttle %.0f mV, turn %.0f mV\n", calThrottle.centerMv, calTurn.centerMv);
}

void nextPage() {
    page = static_cast<Page>((static_cast<uint8_t>(page) + 1) % static_cast<uint8_t>(Page::Count));
    pageChanged = true;
}

void pollButtons(uint32_t now) {
    if (pollButton(&btnMode, now).press) {
        control.modeCount++;
    }
    if (pollButton(&btnStop, now).press) {
        control.stopCount++;
    }
    ButtonEvents cont = pollButton(&btnCont, now);
    if (cont.shortRelease) {
        control.contCount++;
    }
    if (cont.longPress) {
        control.flashCount++;
    }
    ButtonEvents fast = pollButton(&btnFast, now);
    if (fast.shortRelease) {
        speedLvl = static_cast<uint8_t>((speedLvl + 1) % remote_link::SPEED_LEVELS);
    }
    if (fast.longPress) {
        nextPage();
    }
    (void)pollButton(&btnArc, now);
    if (!btnArc.stable) {
        arcArmed = true;
    }
}

bool arcRequested() {
    return arcArmed && btnArc.stable;
}

int batteryPercent(float mv) {
    static const uint16_t MV[] = {3300, 3500, 3600, 3700, 3800, 3900, 4000, 4100, 4200};
    static const uint8_t PCT[] = {0, 5, 15, 30, 50, 65, 80, 90, 100};
    if (mv <= MV[0]) {
        return 0;
    }
    for (int i = 1; i < 9; i++) {
        if (mv <= MV[i]) {
            float k = (mv - MV[i - 1]) / static_cast<float>(MV[i] - MV[i - 1]);
            return static_cast<int>(PCT[i - 1] + k * (PCT[i] - PCT[i - 1]));
        }
    }
    return 100;
}

void sleepForever(const char* why) {
    display.clear();
    display.text(0, 2, "  BATTERY LOW", true);
    display.text(0, 4, why);
    display.text(0, 6, "charge, then switch");
    display.text(0, 7, "off and on");
    for (int i = 0; i < 8; i++) {
        display.flushStep();
    }
    delay(3000);
    display.power(false);
    if (espnowOk) {
        esp_now_deinit();
    }
    WiFi.mode(WIFI_OFF);
    esp_deep_sleep_start();
}

void updateBattery(uint32_t now) {
    if ((now - lastVbatMs) < VBAT_SAMPLE_MS) {
        return;
    }
    lastVbatMs = now;
    vbatRawMv = readMv(PIN_VBAT, 8);
    float mv = vbatRawMv * VBAT_DIVIDER;
    vbatMv = (vbatMv <= 0.0f) ? mv : (0.8f * vbatMv + 0.2f * mv);
    if (VBAT_LOG_MS > 0 && (now - lastVbatLogMs) >= VBAT_LOG_MS) {
        lastVbatLogMs = now;
        Serial.printf("battery: GPIO0 %.0f mV x %.2f = %.0f mV, shown %.0f mV%s\n", vbatRawMv, VBAT_DIVIDER, mv,
                      vbatMv, onUsb() ? " (USB, no battery)" : "");
    }
    if (vbatMv < VBAT_OFF_MV && !onUsb()) {
        if (lowSinceMs == 0) {
            lowSinceMs = now;
        } else if ((now - lowSinceMs) >= VBAT_OFF_DELAY_MS) {
            char t[22];
            snprintf(t, sizeof(t), "VBAT %.2f V", vbatMv / 1000.0f);
            sleepForever(t);
        }
    } else {
        lowSinceMs = 0;
    }
}

void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (data == nullptr || len <= 0 || static_cast<size_t>(len) > remote_link::MAX_LEN) {
        return;
    }
    portENTER_CRITICAL(&rxMux);
    memcpy(rxBuf, data, static_cast<size_t>(len));
    rxLen = static_cast<size_t>(len);
    rxRssi = (info != nullptr && info->rx_ctrl != nullptr) ? static_cast<int8_t>(info->rx_ctrl->rssi) : 0;
    rxReady = true;
    portEXIT_CRITICAL(&rxMux);
}

void setChannel(uint8_t ch, uint32_t now) {
    channel = ch;
    channelSinceMs = now;
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
}

void buildScanOrder() {
    scanCount = 0;
    const uint8_t first[] = {savedChannel, 1, 6, 11};
    for (uint8_t ch : first) {
        bool dup = false;
        for (uint8_t i = 0; i < scanCount; i++) {
            dup = dup || scanOrder[i] == ch;
        }
        if (!dup && ch >= 1 && ch <= MAX_CHANNEL) {
            scanOrder[scanCount++] = ch;
        }
    }
    for (uint8_t ch = 1; ch <= MAX_CHANNEL; ch++) {
        bool dup = false;
        for (uint8_t i = 0; i < scanCount; i++) {
            dup = dup || scanOrder[i] == ch;
        }
        if (!dup) {
            scanOrder[scanCount++] = ch;
        }
    }
}

bool startEspNow() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.disconnect(false, false);
    WiFi.setTxPower(TX_POWER);
    if (esp_now_init() != ESP_OK) {
        return false;
    }
    esp_now_register_recv_cb(onRecv);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = 0;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    return esp_now_add_peer(&peer) == ESP_OK;
}

void pollLink(uint32_t now) {
    uint8_t buf[remote_link::MAX_LEN];
    size_t len = 0;
    int8_t rssi = 0;
    portENTER_CRITICAL(&rxMux);
    bool ready = rxReady;
    if (ready) {
        len = rxLen;
        memcpy(buf, rxBuf, len);
        rssi = rxRssi;
        rxReady = false;
    }
    portEXIT_CRITICAL(&rxMux);

    if (ready) {
        remote_link::Status s;
        if (remote_link::decodeStatus(buf, len, REMOTE_GROUP, &s)) {
            robot = s;
            robotSeen = true;
            robotRssi = rssi;
            lastStatusMs = now;
            statusInWindow++;
            if (linkState != LinkState::Linked) {
                linkState = LinkState::Linked;
                Serial.printf("robot found on channel %u\n", static_cast<unsigned>(channel));
                if (channel != savedChannel) {
                    savedChannel = channel;
                    prefs.putUChar("ch", channel);
                }
            }
        }
    }

    if ((now - statusWindowMs) >= 1000) {
        statusWindowMs = now;
        statusPerSec = statusInWindow;
        statusInWindow = 0;
    }

    if (linkState == LinkState::Linked) {
        if ((now - lastStatusMs) >= LINK_LOST_MS) {
            linkState = LinkState::Searching;
            linkLosses++;
            buildScanOrder();
            scanPos = 0;
            setChannel(scanOrder[0], now);
            Serial.println("robot lost, searching");
        }
    } else if ((now - channelSinceMs) >= SCAN_DWELL_MS) {
        scanPos = static_cast<uint8_t>((scanPos + 1) % scanCount);
        setChannel(scanOrder[scanPos], now);
    }
}

void sendControl(uint32_t now) {
    if (!espnowOk || (now - lastControlMs) < CONTROL_MS) {
        return;
    }
    lastControlMs = now;
    readSticks();
    control.group = REMOTE_GROUP;
    control.seq++;
    control.throttle = throttlePct;
    control.turn = turnPct;
    control.flags = static_cast<uint8_t>(speedLvl & remote_link::CONTROL_SPEED_MASK);
    if (arcRequested()) {
        control.flags |= remote_link::CONTROL_ARC;
    }
    float mv = onUsb() ? 0.0f : (vbatMv > 65000.0f ? 65000.0f : vbatMv);
    control.battMv = static_cast<uint16_t>(mv);
    uint8_t out[remote_link::MAX_LEN];
    size_t n = remote_link::encodeControl(control, out, sizeof(out));
    if (n > 0) {
        (void)esp_now_send(BROADCAST_MAC, out, n);
    }
}

bool robotFresh() {
    return linkState == LinkState::Linked && robotSeen;
}

void row(uint8_t r, const char* text, bool invert = false) {
    char line[22];
    snprintf(line, sizeof(line), "%-21s", text);
    display.text(0, r, line, invert);
}

void drawTop(uint32_t now) {
    char line[24];
    char bat[6];
    if (onUsb()) {
        snprintf(bat, sizeof(bat), " USB");
    } else {
        snprintf(bat, sizeof(bat), "%3d%%", batteryPercent(vbatMv));
    }
    bool low = !onUsb() && vbatMv < VBAT_WARN_MV;
    unsigned p = static_cast<unsigned>(page) + 1;
    if (linkState == LinkState::Linked) {
        snprintf(line, sizeof(line), "ch%-2u%4ddBm %u/4 %s", static_cast<unsigned>(channel),
                 static_cast<int>(robotRssi), p, bat);
        row(0, line, low && ((now / 500) % 2 == 0));
    } else {
        snprintf(line, sizeof(line), "SEARCH ch%-2u %u/4 %s", static_cast<unsigned>(channel), p, bat);
        row(0, line, true);
    }
}

void drawStateRow(uint8_t r) {
    using namespace remote_link;
    char line[24];
    if (!espnowOk) {
        row(r, "ESP-NOW FAILED", true);
    } else if (!robotFresh()) {
        row(r, "no robot");
    } else {
        bool manual = (robot.flags & STATUS_MANUAL) != 0;
        const char* extra = "";
        if (manual) {
            extra = (robot.flags & STATUS_ARMED) ? "ARMED" : "center!";
        } else if (robot.flags & STATUS_AUTO_BLOCKED) {
            extra = "manual only";
        }
        snprintf(line, sizeof(line), "%-8s%13s", wireStateName(robot.state), extra);
        row(r, line, robot.state == WS_ERROR);
    }
}

void drawDrive(uint32_t now) {
    using namespace remote_link;
    (void)now;
    char line[24];
    bool fresh = robotFresh();
    drawStateRow(1);
    row(2, fresh ? robot.detail : "");

    const char* arcText = "";
    if (fresh && (robot.flags2 & STATUS2_ARC)) {
        arcText = "ARC ON";
    } else if ((fresh && (robot.flags2 & STATUS2_ARC_LOCK)) || !arcArmed) {
        arcText = "ARC lock";
    } else if (arcRequested()) {
        arcText = "arc..";
    }
    snprintf(line, sizeof(line), "SPD%u/3 %-5s %s", static_cast<unsigned>(speedLvl + 1),
             (fresh && (robot.flags2 & STATUS2_FLASH)) ? "FLASH" : "", arcText);
    row(3, line, fresh && (robot.flags2 & STATUS2_ARC));

    if (fresh && robot.sonarCm != SONAR_NONE) {
        snprintf(line, sizeof(line), "%3ucm", static_cast<unsigned>(robot.sonarCm));
        display.text(0, 4, line, (robot.flags & STATUS_OBSTACLE) != 0);
        display.bar(32, 127, 4, robot.sonarCm > 100 ? 100 : robot.sonarCm);
    } else {
        display.text(0, 4, fresh ? " --  " : "     ");
        display.bar(32, 127, 4, fresh ? 100 : 0);
    }
    display.text(0, 5, "L    ");
    display.sbar(32, 127, 5, fresh ? robot.leftPct : 0);
    display.text(0, 6, "R    ");
    display.sbar(32, 127, 6, fresh ? robot.rightPct : 0);
    snprintf(line, sizeof(line), "T%+4d R%+4d", static_cast<int>(throttlePct), static_cast<int>(turnPct));
    if (fresh && robot.lastMarker >= 0) {
        char tail[10];
        snprintf(tail, sizeof(tail), " M%d", static_cast<int>(robot.lastMarker));
        strncat(line, tail, sizeof(line) - strlen(line) - 1);
    }
    row(7, line);
}

void drawRobot() {
    using namespace remote_link;
    char line[24];
    bool fresh = robotFresh();
    drawStateRow(1);
    row(2, fresh ? robot.detail : "");
    if (!fresh) {
        for (uint8_t r = 3; r < 8; r++) {
            row(r, "");
        }
        return;
    }
    snprintf(line, sizeof(line), "WiFi%c PC%c LINE%c", (robot.flags & STATUS_WIFI) ? '+' : '-',
             (robot.flags & STATUS_LAPTOP) ? '+' : '-', (robot.flags & STATUS_LINE) ? '+' : '-');
    row(3, line);
    if (robot.sonarCm == SONAR_NONE) {
        snprintf(line, sizeof(line), "sonar --  %s", (robot.flags & STATUS_OBSTACLE) ? "OBSTACLE" : "");
    } else {
        snprintf(line, sizeof(line), "sonar %3ucm %s", static_cast<unsigned>(robot.sonarCm),
                 (robot.flags & STATUS_OBSTACLE) ? "OBSTACLE" : "");
    }
    row(4, line);
    if (robot.lastMarker >= 0) {
        snprintf(line, sizeof(line), "markers %u last %d", static_cast<unsigned>(robot.markers),
                 static_cast<int>(robot.lastMarker));
    } else {
        snprintf(line, sizeof(line), "markers %u", static_cast<unsigned>(robot.markers));
    }
    row(5, line);
    snprintf(line, sizeof(line), "flash %-3s arc %s", (robot.flags2 & STATUS2_FLASH) ? "ON" : "off",
             (robot.flags2 & STATUS2_ARC) ? "ON" : ((robot.flags2 & STATUS2_ARC_LOCK) ? "lock" : "off"));
    row(6, line);
    snprintf(line, sizeof(line), "avoid side %s", (robot.flags2 & STATUS2_AVOID_LEFT) ? "LEFT" : "RIGHT");
    row(7, line);
}

void drawLinkPage(uint32_t now) {
    char line[24];
    snprintf(line, sizeof(line), "channel %u saved %u", static_cast<unsigned>(channel),
             static_cast<unsigned>(savedChannel));
    row(1, line);
    if (robotFresh()) {
        snprintf(line, sizeof(line), "robot %d dBm", static_cast<int>(robotRssi));
    } else {
        snprintf(line, sizeof(line), "searching...");
    }
    row(2, line);
    snprintf(line, sizeof(line), "status %u/s (5 = ok)", static_cast<unsigned>(statusPerSec));
    row(3, line);
    snprintf(line, sizeof(line), "link lost %u times", static_cast<unsigned>(linkLosses));
    row(4, line);
    unsigned age = robotSeen ? static_cast<unsigned>((now - lastStatusMs) > 99999 ? 99999 : now - lastStatusMs) : 0;
    snprintf(line, sizeof(line), "last status %u ms", age);
    row(5, line);
    snprintf(line, sizeof(line), "sent seq %u", static_cast<unsigned>(control.seq));
    row(6, line);
    snprintf(line, sizeof(line), "remote %s", (robotFresh() && (robot.flags & remote_link::STATUS_REMOTE))
                                                  ? "heard by robot"
                                                  : "-");
    row(7, line);
}

void drawRemotePage() {
    char line[24];
    if (onUsb()) {
        snprintf(line, sizeof(line), "power: USB");
    } else {
        snprintf(line, sizeof(line), "bat %.2fV %d%% %s", vbatMv / 1000.0f, batteryPercent(vbatMv),
                 vbatMv < VBAT_WARN_MV ? "LOW" : "");
    }
    row(1, line);
    snprintf(line, sizeof(line), "GPIO0 %.0fmV x%.2f", vbatRawMv, VBAT_DIVIDER);
    row(2, line);
    snprintf(line, sizeof(line), "T c%4.0f now%4.0f", calThrottle.centerMv, throttleMv);
    row(3, line);
    snprintf(line, sizeof(line), "R c%4.0f now%4.0f", calTurn.centerMv, turnMv);
    row(4, line);
    snprintf(line, sizeof(line), "arc %s %4umV%s", btnArc.stable ? "DOWN" : "up",
             static_cast<unsigned>(analogReadMilliVolts(PIN_ARC_SW)), arcArmed ? "" : " rel");
    row(5, line);
    snprintf(line, sizeof(line), "fw %s proto v%u", REMOTE_FW, static_cast<unsigned>(remote_link::VERSION));
    row(6, line);
    row(7, "FAST hold: next page");
}

void drawUi(uint32_t now) {
    if ((now - lastUiMs) < UI_MS) {
        return;
    }
    lastUiMs = now;
    if (pageChanged) {
        pageChanged = false;
        display.clear();
    }
    drawTop(now);
    switch (page) {
        case Page::Drive:
            drawDrive(now);
            break;
        case Page::Robot:
            drawRobot();
            break;
        case Page::Link:
            drawLinkPage(now);
            break;
        case Page::Remote:
        case Page::Count:
            drawRemotePage();
            break;
    }
}

void setup() {
    Serial.begin(115200);
    const uint8_t buttons[] = {PIN_BTN_MODE, PIN_BTN_STOP, PIN_BTN_CONT, PIN_BTN_FAST, PIN_R_SW};
    for (uint8_t pin : buttons) {
        pinMode(pin, INPUT_PULLUP);
    }
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
    (void)analogReadMilliVolts(PIN_ARC_SW);
    gpio_pullup_en(static_cast<gpio_num_t>(PIN_ARC_SW));
    gpio_pulldown_dis(static_cast<gpio_num_t>(PIN_ARC_SW));

    Wire.begin(PIN_SDA, PIN_SCL, 400000);
    if (!display.begin(OLED_ADDR, OLED_FLIP)) {
        Serial.println("OLED not found");
    }
    display.text(0, 0, "SLEDynamics remote");
    display.text(0, 2, "keep sticks released");
    for (int i = 0; i < 8; i++) {
        display.flushStep();
    }

    delay(300);
    calibrateSticks();
    vbatRawMv = readMv(PIN_VBAT, 16);
    vbatMv = vbatRawMv * VBAT_DIVIDER;
    Serial.printf("remote fw %s, protocol v%u, battery %.0f mV%s\n", REMOTE_FW,
                  static_cast<unsigned>(remote_link::VERSION), vbatMv, onUsb() ? " (USB)" : "");

    prefs.begin("remote", false);
    savedChannel = prefs.getUChar("ch", 1);
    if (savedChannel < 1 || savedChannel > MAX_CHANNEL) {
        savedChannel = 1;
    }
    espnowOk = startEspNow();
    if (!espnowOk) {
        Serial.println("ESP-NOW init failed");
    }
    buildScanOrder();
    scanPos = 0;
    setChannel(scanOrder[0], millis());
    display.clear();
}

void loop() {
    uint32_t now = millis();
    pollButtons(now);
    pollLink(now);
    sendControl(now);
    updateBattery(now);
    drawUi(now);
    display.flushStep();
}
