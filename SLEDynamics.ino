#include <Arduino.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include "config.h"
#include "secrets.h"
#include "marker_rules.h"
#include "line_protocol.h"
#include "line_pid.h"
#include "motor_mix.h"
#include "assist_plan.h"
#include "remote_link.h"

enum class LogLevel : uint8_t {
    Debug = LOG_LEVEL_DEBUG,
    Info = LOG_LEVEL_INFO,
    Warn = LOG_LEVEL_WARN,
    Error = LOG_LEVEL_ERROR
};

enum class LedMode : uint8_t {
    Off,
    GreenBlink,
    GreenSolid,
    GreenBlinkCount,
    Obstacle,
    Warn,
    Error,
    Mission,
    Manual,
    ManualLost,
    Blocked
};

enum class BuzzEvent : uint8_t {
    Start,
    Marker,
    Warning,
    Error,
    MissionComplete,
    PowerOff,
    SelfCheck,
    Count
};

enum class BuzzPhase : uint8_t {
    Idle,
    On,
    Off
};

enum class State : uint8_t {
    SelfCheck,
    WaitReady,
    Running,
    MarkerStop,
    ObstacleAvoid,
    Error,
    PowerOff,
    Manual
};

enum class SelfStep : uint8_t {
    Serial,
    LedGreen,
    LedRed,
    Buzzer,
    Sonar,
    Wifi,
    Hello,
    Line,
    Markers,
    Done
};

enum class AvoidStep : uint8_t {
    Stop,
    Back,
    LookFirst,
    MeasureFirst,
    LookSecond,
    MeasureSecond,
    TurnBack,
    TurnOut,
    Arc,
    Align
};

enum class PingResult : uint8_t {
    NoSensor,
    NoEcho,
    Echo
};

struct BuzzerPattern {
    uint16_t freq;
    uint16_t on_ms;
    uint16_t off_ms;
    uint8_t reps;
};

struct LedState {
    LedMode mode;
    bool greenOn;
    bool redOn;
    bool phaseOn;
    uint32_t lastToggleMs;
    uint32_t lastUpdateMs;
    uint8_t blinkDone;
    uint8_t blinkTarget;
    bool countFinished;
};

struct BuzzerState {
    const BuzzerPattern* pat;
    BuzzEvent event;
    BuzzPhase phase;
    uint8_t repsDone;
    uint32_t phaseStartMs;
    uint32_t lastUpdateMs;
    bool queued;
    BuzzEvent queuedEvent;
};

struct SonarState {
    uint32_t lastPingMs;
    bool pending;
    uint32_t sampleCount;
    PingResult last;
    uint16_t distanceCm;
    uint8_t nearCount;
    uint8_t clearCount;
    bool obstacle;
    uint32_t lastNoSensorLogMs;
};

struct MotorChannel {
    int16_t target;
    int16_t actual;
    int16_t rampFrom;
    uint32_t rampStartMs;
    bool ramping;
    bool soft;
};

struct LineState {
    bool any;
    uint32_t seq;
    uint32_t lastMs;
    LinePacket pkt;
};

struct DriveState {
    LinePid pid;
    uint32_t seq;
    uint32_t lastMs;
    bool lostGrace;
    uint32_t lostSince;
    bool lostStopped;
};

struct AvoidRun {
    AvoidStep step;
    uint32_t stepMs;
    bool sawLost;
    uint8_t retries;
    uint8_t episodes;
    uint32_t lastDoneMs;
    bool right;
    uint16_t firstCm;
    uint16_t secondCm;
    uint32_t lastSample;
};

struct ArcState {
    bool on;
    uint32_t onMs;
    uint32_t offMs;
    bool needRelease;
};

struct RemoteState {
    bool started;
    uint32_t lastMs;
    remote_link::Control ctl;
    remote_link::PressTracker presses;
    uint32_t lastStatusMs;
    bool armed;
};

const int STATUS_SLOTS = 10;
const int STATUS_LINE_LEN = 80;
const size_t UART_LINE_LEN = 48;
const size_t CMD_LINE_LEN = 64;
const uint32_t SONAR_US_PER_CM = 58;

struct SelfRun {
    SelfStep step;
    uint32_t stepStartMs;
    bool anyFail;
    bool statusFlushed;
    bool armed;
    uint32_t sonarLastCount;
    uint8_t sonarSamples;
    bool sonarAlive;
    bool sonarEcho;
    uint16_t sonarMinCm;
    uint8_t helloSent;
    uint32_t helloLastMs;
    char statusLines[STATUS_SLOTS][STATUS_LINE_LEN];
    uint8_t statusCount;
};

LedState ledState = {LedMode::Off, false, false, false, 0, 0, 0, 0, false};
BuzzerState buzzerState = {nullptr, BuzzEvent::Start, BuzzPhase::Idle, 0, 0, 0, false, BuzzEvent::Start};
SonarState sonarState = {0, false, 0, PingResult::NoEcho, 0, 0, 0, false, 0};
WiFiUDP udp;

State state = State::SelfCheck;
SelfRun selfRun = {};
AvoidRun avoid = {AvoidStep::Stop, 0, false, 0, 0, 0, AVOID_FIRST_RIGHT, 0, 0, 0};
ArcState arc = {false, 0, 0, true};

MarkerLog markerLog;
uint32_t markerStopMs = 0;
bool flashOn = false;

bool waitHold = false;
uint32_t waitSince = 0;
uint32_t markerStopSince = 0;
bool stopAfterCheck = false;
const char* errorCode = "";
bool errorFatal = false;

bool autoBlockedWifi = false;
bool autoBlockedLaptop = false;

bool lineMonitorArmed = false;
LineState lineState = {false, 0, 0, {true, false, false, false, 0, 0}};
DriveState drive = {};

enum class AssistStep : uint8_t {
    Idle,
    Settle,
    Back,
    TurnSide,
    MeasureSide,
    TurnOther,
    MeasureOther,
    TurnFace,
    SideOut,
    TurnFwd,
    Pass,
    TurnIn,
    SideBack,
    TurnHeading,
    TestDrive,
    TestTurn
};
struct AssistRun {
    AssistStep step;
    uint32_t stepMs;
    uint32_t durMs;
    bool settling;
    uint32_t settleMs;
    bool right;
    uint16_t freeCm;
    uint32_t lastSample;
    uint32_t sideMs;
    uint32_t passMs;
    uint32_t backMs;
    uint32_t turn90Ms;
    float sideFreeCm;
};
bool assistOn = ASSIST_AT_BOOT;
AssistRun assist = {};
uint32_t lastForwardMs = 0;
uint8_t assistNearReads = 0;
uint32_t assistNearSample = 0;
const MotorShape autoShape = {AUTO_MAX_PWM, MOTOR_MIN_PWM, MOTOR_STOP_PWM};
const MotorShape manualShape = {MAX_PWM, MOTOR_MIN_PWM, MOTOR_STOP_PWM};
const PidConfig pidConfig = {KP, KI, KD, I_CLAMP, static_cast<float>(MAX_DIFF), PID_DT, PID_INVERT};

uint32_t obstacleSinceMs = 0;

bool wifiUp = false;
bool wifiRadioReady = false;
bool udpReady = false;
uint32_t wifiDownSince = 0;
uint32_t lastWifiBeginMs = 0;
bool laptopKnown = false;
bool laptopAck = false;
IPAddress laptopIp;
uint32_t laptopLastMs = 0;
uint32_t lastHeartbeatMs = 0;

RemoteState remote = {};

char logRing[LOG_RING_LEN][LOG_LINE_LEN];
size_t logRingHead = 0;
size_t logRingCount = 0;

char uartBuf[UART_LINE_LEN];
uint8_t uartLen = 0;
bool uartOverflow = false;
uint32_t lastMalformedMs = 0;

char serialCmdBuf[CMD_LINE_LEN];
uint8_t serialCmdLen = 0;

MotorChannel motorLeft = {0, 0, 0, 0, false, false};
MotorChannel motorRight = {0, 0, 0, 0, false, false};
uint32_t lastMotorTickMs = 0;

portMUX_TYPE sonarMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t echoRiseUs = 0;
volatile uint32_t echoFallUs = 0;
volatile bool echoRose = false;
volatile bool echoFell = false;

portMUX_TYPE remoteMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t remoteRxBuf[remote_link::MAX_LEN];
volatile size_t remoteRxLen = 0;
volatile bool remoteRxReady = false;

const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static const BuzzerPattern BUZZ_PATTERNS[] = {
    { BUZZ_START_FREQ, BUZZ_START_ON_MS, BUZZ_START_OFF_MS, BUZZ_START_REPS },
    { BUZZ_MARKER_FREQ, BUZZ_MARKER_ON_MS, BUZZ_MARKER_OFF_MS, BUZZ_MARKER_REPS },
    { BUZZ_WARNING_FREQ, BUZZ_WARNING_ON_MS, BUZZ_WARNING_OFF_MS, BUZZ_WARNING_REPS },
    { BUZZ_ERROR_FREQ, BUZZ_ERROR_ON_MS, BUZZ_ERROR_OFF_MS, BUZZ_ERROR_REPS },
    { BUZZ_MISSION_FREQ, BUZZ_MISSION_ON_MS, BUZZ_MISSION_OFF_MS, BUZZ_MISSION_REPS },
    { BUZZ_POWEROFF_FREQ, BUZZ_POWEROFF_ON_MS, BUZZ_POWEROFF_OFF_MS, BUZZ_POWEROFF_REPS },
    { BUZZ_SELF_FREQ, BUZZ_SELF_ON_MS, BUZZ_SELF_OFF_MS, BUZZ_SELF_REPS }
};

static_assert(sizeof(BUZZ_PATTERNS) / sizeof(BUZZ_PATTERNS[0]) == static_cast<size_t>(BuzzEvent::Count),
              "buzz pattern table");

static const uint8_t MOTOR_PINS[] = {
    PIN_MOTOR_L_EN, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2,
    PIN_MOTOR_R_EN, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4
};

void logEvent(LogLevel level, const char* code, const char* fmt, ...)
    __attribute__((format(printf, 3, 4)));
void enterRunning(uint32_t now);
void enterWaitReady(uint32_t now, bool hold);
void enterError(const char* code);

const char* logLevelName(LogLevel level) {
    switch (level) {
        case LogLevel::Debug:
            return "DEBUG";
        case LogLevel::Info:
            return "INFO";
        case LogLevel::Warn:
            return "WARN";
        case LogLevel::Error:
            return "ERROR";
    }
    return "ERROR";
}

const char* stateName(State s) {
    switch (s) {
        case State::SelfCheck:
            return "SELF_CHECK";
        case State::WaitReady:
            return "WAIT_READY";
        case State::Running:
            return "RUNNING";
        case State::MarkerStop:
            return "MARKER_STOP";
        case State::ObstacleAvoid:
            return "OBSTACLE_AVOID";
        case State::Error:
            return "ERROR";
        case State::PowerOff:
            return "POWEROFF";
        case State::Manual:
            return "MANUAL";
    }
    return "ERROR";
}

uint8_t wireState(State s) {
    switch (s) {
        case State::SelfCheck:
            return remote_link::WS_SELF_CHECK;
        case State::WaitReady:
            return remote_link::WS_WAIT_READY;
        case State::Running:
            return remote_link::WS_RUNNING;
        case State::MarkerStop:
            return remote_link::WS_MARKER_STOP;
        case State::ObstacleAvoid:
            return remote_link::WS_OBSTACLE_AVOID;
        case State::Error:
            return remote_link::WS_ERROR;
        case State::PowerOff:
            return remote_link::WS_POWEROFF;
        case State::Manual:
            return remote_link::WS_MANUAL;
    }
    return remote_link::WS_ERROR;
}

const char* avoidStepName(AvoidStep s) {
    switch (s) {
        case AvoidStep::Stop:
            return "STOP";
        case AvoidStep::Back:
            return "BACK";
        case AvoidStep::LookFirst:
            return "LOOK_1";
        case AvoidStep::MeasureFirst:
            return "MEASURE_1";
        case AvoidStep::LookSecond:
            return "LOOK_2";
        case AvoidStep::MeasureSecond:
            return "MEASURE_2";
        case AvoidStep::TurnBack:
            return "TURN_BACK";
        case AvoidStep::TurnOut:
            return "TURN_OUT";
        case AvoidStep::Arc:
            return "ARC";
        case AvoidStep::Align:
            return "ALIGN";
    }
    return "STOP";
}

const char* ledModeName(LedMode mode) {
    switch (mode) {
        case LedMode::Off:
            return "OFF";
        case LedMode::GreenBlink:
            return "GREEN_BLINK";
        case LedMode::GreenSolid:
            return "GREEN_SOLID";
        case LedMode::GreenBlinkCount:
            return "GREEN_BLINK_COUNT";
        case LedMode::Obstacle:
            return "OBSTACLE";
        case LedMode::Warn:
            return "WARN";
        case LedMode::Error:
            return "ERROR";
        case LedMode::Mission:
            return "MISSION";
        case LedMode::Manual:
            return "MANUAL";
        case LedMode::ManualLost:
            return "MANUAL_LOST";
        case LedMode::Blocked:
            return "BLOCKED";
    }
    return "OFF";
}

const char* buzzEventCode(BuzzEvent ev) {
    switch (ev) {
        case BuzzEvent::Start:
            return "BUZZ_START";
        case BuzzEvent::Marker:
            return "BUZZ_MARKER";
        case BuzzEvent::Warning:
            return "BUZZ_WARNING";
        case BuzzEvent::Error:
            return "BUZZ_ERROR";
        case BuzzEvent::MissionComplete:
            return "BUZZ_MISSION";
        case BuzzEvent::PowerOff:
            return "BUZZ_POWEROFF";
        case BuzzEvent::SelfCheck:
            return "BUZZ_SELF";
        case BuzzEvent::Count:
            break;
    }
    return "BUZZ_START";
}

const char* errorText(const char* code) {
    if (strcmp(code, "LINE_CAM_TIMEOUT") == 0) {
        return "line camera silent";
    }
    if (strcmp(code, "LINE_CAM_FAULT") == 0) {
        return "line camera reports NOCAM";
    }
    if (strcmp(code, "LINE_LOST") == 0) {
        return "line lost";
    }
    if (strcmp(code, "LINE_LOST_AFTER_AVOID") == 0) {
        return "no line after avoid";
    }
    if (strcmp(code, "OBSTACLE_STUCK") == 0) {
        return "obstacle stuck";
    }
    if (strcmp(code, "WIFI_LOST_LONG") == 0) {
        return "wifi lost too long";
    }
    if (strcmp(code, "SELF_CHECK_FAIL") == 0) {
        return "self check failed: REBOOT, or drive by hand (remote MODE)";
    }
    return "fault";
}

bool autoBlocked() {
    return !USE_LINE_CAMERA || autoBlockedWifi || autoBlockedLaptop;
}

const char* autoBlockReason() {
    if (!USE_LINE_CAMERA) {
        return "NO_LINE_CAM";
    }
    return autoBlockedWifi ? "NO_WIFI" : (autoBlockedLaptop ? "NO_LAPTOP" : "");
}

bool laptopFresh(uint32_t now) {
    return laptopKnown && (now - laptopLastMs) < LAPTOP_STALE_MS;
}

bool udpSend(const char* line) {
    if (!wifiRadioReady || !udpReady || WiFi.status() != WL_CONNECTED) {
        return false;
    }

    IPAddress dest(255, 255, 255, 255);
    if (laptopFresh(millis())) {
        dest = laptopIp;
    } else {
        IPAddress parsed;
        if (LAPTOP_IP[0] != '\0' && parsed.fromString(LAPTOP_IP)) {
            dest = parsed;
        }
    }

    if (!udp.beginPacket(dest, UDP_REMOTE_PORT)) {
        return false;
    }
    size_t len = strlen(line);
    (void)udp.write(reinterpret_cast<const uint8_t*>(line), len);
    return udp.endPacket() == 1;
}

void ringPush(const char* line) {
    if (logRingCount >= LOG_RING_LEN) {
        logRingHead = (logRingHead + 1) % LOG_RING_LEN;
        logRingCount--;
    }
    size_t slot = (logRingHead + logRingCount) % LOG_RING_LEN;
    size_t n = strlen(line);
    if (n >= LOG_LINE_LEN) {
        n = LOG_LINE_LEN - 1;
    }
    memcpy(logRing[slot], line, n);
    logRing[slot][n] = '\0';
    if (n == 0 || logRing[slot][n - 1] != '\n') {
        if (n + 1 < LOG_LINE_LEN) {
            logRing[slot][n] = '\n';
            logRing[slot][n + 1] = '\0';
        } else {
            logRing[slot][n - 1] = '\n';
        }
    }
    logRingCount++;
}

void flushLogRing() {
    while (logRingCount > 0) {
        if (!udpSend(logRing[logRingHead])) {
            break;
        }
        logRingHead = (logRingHead + 1) % LOG_RING_LEN;
        logRingCount--;
    }
}

void logEvent(LogLevel level, const char* code, const char* fmt, ...) {
    if (static_cast<uint8_t>(level) < DEBUG_LEVEL) {
        return;
    }

    static char buf[LOG_BUFFER_SIZE];
    const size_t maxContent = LOG_BUFFER_SIZE - 2;

    int prefixLen = snprintf(buf, maxContent + 1, "LOG:%s:%s:", logLevelName(level), code);
    size_t used = 0;
    if (prefixLen > 0) {
        used = static_cast<size_t>(prefixLen);
        if (used > maxContent) {
            used = maxContent;
        }
    }

    if (used < maxContent) {
        va_list args;
        va_start(args, fmt);
        int msgLen = vsnprintf(buf + used, (maxContent - used) + 1, fmt, args);
        va_end(args);
        if (msgLen > 0) {
            size_t msgUsed = static_cast<size_t>(msgLen);
            if (msgUsed > (maxContent - used)) {
                msgUsed = maxContent - used;
            }
            used += msgUsed;
        }
    }

    buf[used] = '\n';
    used++;
    buf[used] = '\0';
    Serial.write(buf, used);
    if (logRingCount > 0) {
        flushLogRing();
    }
    if (logRingCount > 0 || !udpSend(buf)) {
        ringPush(buf);
    }
}

void setState(State next) {
    if (next != state) {
        logEvent(LogLevel::Info, "STATE", "%s -> %s", stateName(state), stateName(next));
    }
    state = next;
}

void releaseSleepHolds() {
    gpio_deep_sleep_hold_dis();
    for (uint8_t pin : MOTOR_PINS) {
        gpio_hold_dis(static_cast<gpio_num_t>(pin));
    }
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_LED_GREEN));
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_LED_RED));
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_BUZZER));
    gpio_hold_dis(static_cast<gpio_num_t>(PIN_ARC_RELAY));
}

void arcWrite(bool on) {
    if (!on && ARC_OPEN_DRAIN) {
        pinMode(PIN_ARC_RELAY, INPUT);
        return;
    }
    uint8_t level = (on == ARC_ACTIVE_HIGH) ? HIGH : LOW;
    pinMode(PIN_ARC_RELAY, OUTPUT);
    digitalWrite(PIN_ARC_RELAY, level);
}

void initArcPinSafe() {
    arcWrite(false);
}

void initMotorPinsSafe() {
    for (uint8_t pin : MOTOR_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}

void initIndicatorPinsSafe() {
    pinMode(PIN_LED_GREEN, OUTPUT);
    digitalWrite(PIN_LED_GREEN, LOW);
    pinMode(PIN_LED_RED, OUTPUT);
    digitalWrite(PIN_LED_RED, LOW);
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);
}

void holdPinsLowForSleep() {
    noTone(PIN_BUZZER);
    ledcWrite(PIN_MOTOR_L_EN, 0);
    ledcWrite(PIN_MOTOR_R_EN, 0);
    ledcDetach(PIN_MOTOR_L_EN);
    ledcDetach(PIN_MOTOR_R_EN);
    for (uint8_t pin : MOTOR_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
        gpio_hold_en(static_cast<gpio_num_t>(pin));
    }
    const uint8_t quiet[] = {PIN_LED_GREEN, PIN_LED_RED, PIN_BUZZER};
    for (uint8_t pin : quiet) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
        gpio_hold_en(static_cast<gpio_num_t>(pin));
    }
    arcWrite(false);
    gpio_hold_en(static_cast<gpio_num_t>(PIN_ARC_RELAY));
    gpio_deep_sleep_hold_en();
}

void writeLeds(bool green, bool red) {
    if (green != ledState.greenOn) {
        ledState.greenOn = green;
        digitalWrite(PIN_LED_GREEN, green ? HIGH : LOW);
    }
    if (red != ledState.redOn) {
        ledState.redOn = red;
        digitalWrite(PIN_LED_RED, red ? HIGH : LOW);
    }
}

void setLedMode(LedMode mode, uint8_t count) {
    uint32_t now = millis();
    ledState.mode = mode;
    ledState.phaseOn = true;
    ledState.lastToggleMs = now;
    ledState.lastUpdateMs = now;
    ledState.blinkDone = 0;
    ledState.blinkTarget = count;
    ledState.countFinished = false;

    switch (mode) {
        case LedMode::Off:
            writeLeds(false, false);
            break;
        case LedMode::GreenBlink:
        case LedMode::GreenSolid:
        case LedMode::GreenBlinkCount:
        case LedMode::Mission:
        case LedMode::Manual:
            writeLeds(true, false);
            break;
        case LedMode::Obstacle:
        case LedMode::Warn:
            writeLeds(true, true);
            break;
        case LedMode::Error:
        case LedMode::ManualLost:
        case LedMode::Blocked:
            writeLeds(false, true);
            break;
    }

    if (mode == LedMode::GreenBlinkCount) {
        logEvent(LogLevel::Debug, "LED_MODE", "%s n=%u", ledModeName(mode), static_cast<unsigned>(count));
    } else {
        logEvent(LogLevel::Debug, "LED_MODE", "%s", ledModeName(mode));
    }
}

void setLedModeIfChanged(LedMode mode) {
    if (ledState.mode != mode) {
        setLedMode(mode, 0);
    }
}

bool blinkTick(uint32_t now, uint16_t onMs, uint16_t offMs) {
    uint32_t limit = ledState.phaseOn ? onMs : offMs;
    if ((now - ledState.lastToggleMs) >= limit) {
        ledState.phaseOn = !ledState.phaseOn;
        ledState.lastToggleMs = now;
    }
    return ledState.phaseOn;
}

void updateLed(uint32_t now) {
    if ((now - ledState.lastUpdateMs) < LED_UPDATE_MS) {
        return;
    }
    ledState.lastUpdateMs = now;

    switch (ledState.mode) {
        case LedMode::Off:
            writeLeds(false, false);
            break;
        case LedMode::GreenSolid:
            writeLeds(true, false);
            break;
        case LedMode::Error:
            writeLeds(false, true);
            break;
        case LedMode::GreenBlink:
            writeLeds(blinkTick(now, LED_FAST_ON_MS, LED_FAST_OFF_MS), false);
            break;
        case LedMode::Obstacle:
            writeLeds(true, blinkTick(now, LED_OBSTACLE_ON_MS, LED_OBSTACLE_OFF_MS));
            break;
        case LedMode::Warn:
            writeLeds(true, blinkTick(now, LED_WARN_ON_MS, LED_WARN_OFF_MS));
            break;
        case LedMode::Mission:
            writeLeds(blinkTick(now, LED_MISSION_ON_MS, LED_MISSION_OFF_MS), false);
            break;
        case LedMode::Manual: {
            bool g = blinkTick(now, LED_MANUAL_MS, LED_MANUAL_MS);
            writeLeds(g, !g);
            break;
        }
        case LedMode::ManualLost:
            writeLeds(false, blinkTick(now, LED_OBSTACLE_ON_MS, LED_OBSTACLE_OFF_MS));
            break;
        case LedMode::Blocked:
            writeLeds(false, blinkTick(now, LED_BLOCKED_MS, LED_BLOCKED_MS));
            break;
        case LedMode::GreenBlinkCount:
            if (ledState.countFinished) {
                writeLeds(false, false);
            } else if (ledState.phaseOn) {
                if ((now - ledState.lastToggleMs) >= LED_FAST_ON_MS) {
                    ledState.phaseOn = false;
                    ledState.lastToggleMs = now;
                    writeLeds(false, false);
                }
            } else if ((now - ledState.lastToggleMs) >= LED_FAST_OFF_MS) {
                ledState.blinkDone++;
                if (ledState.blinkDone >= ledState.blinkTarget) {
                    ledState.countFinished = true;
                    writeLeds(false, false);
                } else {
                    ledState.phaseOn = true;
                    ledState.lastToggleMs = now;
                    writeLeds(true, false);
                }
            }
            break;
    }
}

void applyRunningLed() {
    if (state != State::Running) {
        return;
    }
    setLedModeIfChanged(wifiUp ? LedMode::GreenSolid : LedMode::Warn);
}

const uint32_t BUZZER_PIN_LOW_AFTER_MS = 20;
bool buzzerPinLoose = false;
uint32_t buzzerLooseMs = 0;

void buzzerTone(uint16_t freq) {
    buzzerPinLoose = false;
    tone(PIN_BUZZER, freq);
}

void buzzerSilence() {
    noTone(PIN_BUZZER);
    buzzerPinLoose = true;
    buzzerLooseMs = millis();
}

void buzzerPinLowIfDue(uint32_t now) {
    if (buzzerPinLoose && buzzerState.phase != BuzzPhase::On && (now - buzzerLooseMs) >= BUZZER_PIN_LOW_AFTER_MS) {
        buzzerPinLoose = false;
        pinMode(PIN_BUZZER, OUTPUT);
        digitalWrite(PIN_BUZZER, LOW);
    }
}

void buzzerStart(BuzzEvent ev) {
    if (buzzerState.phase != BuzzPhase::Idle) {
        buzzerSilence();
    }
    if (static_cast<uint8_t>(ev) >= static_cast<uint8_t>(BuzzEvent::Count)) {
        buzzerState.phase = BuzzPhase::Idle;
        buzzerState.pat = nullptr;
        return;
    }

    const BuzzerPattern* pat = &BUZZ_PATTERNS[static_cast<uint8_t>(ev)];
    uint32_t now = millis();
    buzzerState.pat = pat;
    buzzerState.event = ev;
    buzzerState.repsDone = 0;
    buzzerState.lastUpdateMs = now;

    if (pat->reps == 0) {
        buzzerState.phase = BuzzPhase::Idle;
        return;
    }

    buzzerState.phase = BuzzPhase::On;
    buzzerState.phaseStartMs = now;
    buzzerTone(pat->freq);
    logEvent(LogLevel::Debug, buzzEventCode(ev), "f=%u on=%u off=%u reps=%u",
             static_cast<unsigned>(pat->freq),
             static_cast<unsigned>(pat->on_ms),
             static_cast<unsigned>(pat->off_ms),
             static_cast<unsigned>(pat->reps));
}

void buzzerPlay(BuzzEvent ev) {
    buzzerState.queued = false;
    buzzerStart(ev);
}

void buzzerQueue(BuzzEvent ev) {
    if (buzzerState.phase == BuzzPhase::Idle) {
        buzzerStart(ev);
        return;
    }
    buzzerState.queued = true;
    buzzerState.queuedEvent = ev;
}

bool buzzerIsIdle() {
    return buzzerState.phase == BuzzPhase::Idle && !buzzerState.queued;
}

void updateBuzzer(uint32_t now) {
    if ((now - buzzerState.lastUpdateMs) < BUZZER_UPDATE_MS) {
        return;
    }
    buzzerState.lastUpdateMs = now;
    buzzerPinLowIfDue(now);

    if (buzzerState.phase == BuzzPhase::Idle || buzzerState.pat == nullptr) {
        if (buzzerState.queued) {
            buzzerState.queued = false;
            buzzerStart(buzzerState.queuedEvent);
        }
        return;
    }

    const BuzzerPattern* pat = buzzerState.pat;
    uint32_t elapsed = now - buzzerState.phaseStartMs;

    if (buzzerState.phase == BuzzPhase::On) {
        if (elapsed >= pat->on_ms) {
            buzzerSilence();
            buzzerState.repsDone++;
            if (pat->off_ms == 0) {
                if (buzzerState.repsDone >= pat->reps) {
                    buzzerState.phase = BuzzPhase::Idle;
                } else {
                    buzzerTone(pat->freq);
                    buzzerState.phaseStartMs = now;
                }
            } else {
                buzzerState.phase = BuzzPhase::Off;
                buzzerState.phaseStartMs = now;
            }
        }
    } else if (buzzerState.phase == BuzzPhase::Off) {
        if (elapsed >= pat->off_ms) {
            if (buzzerState.repsDone >= pat->reps) {
                buzzerState.phase = BuzzPhase::Idle;
            } else {
                buzzerTone(pat->freq);
                buzzerState.phase = BuzzPhase::On;
                buzzerState.phaseStartMs = now;
            }
        }
    }
}

void writeBridge(uint8_t en, uint8_t inA, uint8_t inB, int16_t signedPwm, bool invert) {
    int32_t pwm = signedPwm;
    if (invert) {
        pwm = -pwm;
    }
    if (pwm == 0) {
        digitalWrite(inA, LOW);
        digitalWrite(inB, LOW);
        ledcWrite(en, 0);
        return;
    }
    if (pwm > 0) {
        digitalWrite(inA, HIGH);
        digitalWrite(inB, LOW);
    } else {
        digitalWrite(inA, LOW);
        digitalWrite(inB, HIGH);
        pwm = -pwm;
    }
    if (pwm > MAX_PWM) {
        pwm = MAX_PWM;
    }
    ledcWrite(en, static_cast<uint32_t>(pwm));
}

void applyBridges(int16_t left, int16_t right) {
    int16_t leftCmd = left;
    int16_t rightCmd = right;
    if (MOTOR_SWAP) {
        int16_t tmp = leftCmd;
        leftCmd = rightCmd;
        rightCmd = tmp;
    }
    writeBridge(PIN_MOTOR_L_EN, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, leftCmd, MOTOR_LEFT_INVERT);
    writeBridge(PIN_MOTOR_R_EN, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4, rightCmd, MOTOR_RIGHT_INVERT);
}

void setRampTarget(MotorChannel* ch, int16_t target, bool soft) {
    if (ch->target == target && ch->soft == soft && (ch->ramping || ch->actual == target)) {
        return;
    }
    if (soft && ch->soft && ch->ramping) {
        ch->target = target;
        return;
    }
    ch->rampFrom = ch->actual;
    ch->target = target;
    ch->rampStartMs = millis();
    ch->ramping = (ch->actual != target);
    ch->soft = soft;
}

void motorSnap(int16_t left, int16_t right) {
    motorLeft = {left, left, left, millis(), false, false};
    motorRight = {right, right, right, millis(), false, false};
    applyBridges(left, right);
}

void motorRamp(int16_t left, int16_t right) {
    setRampTarget(&motorLeft, left, false);
    setRampTarget(&motorRight, right, false);
}

void motorRampSoft(int16_t left, int16_t right) {
    setRampTarget(&motorLeft, left, true);
    setRampTarget(&motorRight, right, true);
}

void stepSoft(MotorChannel* ch, uint32_t now) {
    uint32_t dt = now - ch->rampStartMs;
    ch->rampStartMs = now;
    int32_t a = ch->actual;
    int32_t t = ch->target;
    bool speedingUp = (abs(t) > abs(a)) && (a == 0 || (a > 0) == (t > 0));
    int32_t rate = speedingUp ? MANUAL_ACCEL_PER_S : MANUAL_DECEL_PER_S;
    int32_t step = static_cast<int32_t>((static_cast<uint32_t>(rate) * dt) / 1000u);
    if (step < 1) {
        step = 1;
    }
    if (t > a) {
        a = (a + step > t) ? t : a + step;
    } else {
        a = (a - step < t) ? t : a - step;
    }
    ch->actual = static_cast<int16_t>(a);
    ch->ramping = (a != t);
}

void stepChannel(MotorChannel* ch, uint32_t now) {
    if (!ch->ramping) {
        return;
    }
    if (ch->soft) {
        stepSoft(ch, now);
        return;
    }
    uint32_t elapsed = now - ch->rampStartMs;
    if (RAMP_MS == 0 || elapsed >= RAMP_MS) {
        ch->actual = ch->target;
        ch->ramping = false;
        return;
    }
    int32_t from = ch->rampFrom;
    int32_t to = ch->target;
    int32_t value = from + ((to - from) * static_cast<int32_t>(elapsed)) / static_cast<int32_t>(RAMP_MS);
    ch->actual = static_cast<int16_t>(value);
}

void updateMotors(uint32_t now) {
    if (lastMotorTickMs != 0 && (now - lastMotorTickMs) < MOTOR_TICK_MS) {
        return;
    }
    lastMotorTickMs = now;
    stepChannel(&motorLeft, now);
    stepChannel(&motorRight, now);
    applyBridges(motorLeft.actual, motorRight.actual);
}

void IRAM_ATTR onEchoEdge() {
    uint32_t t = micros();
    bool high = gpio_get_level(static_cast<gpio_num_t>(PIN_US_ECHO)) != 0;
    portENTER_CRITICAL_ISR(&sonarMux);
    if (high) {
        echoRiseUs = t;
        echoRose = true;
        echoFell = false;
    } else if (echoRose && !echoFell) {
        echoFallUs = t;
        echoFell = true;
    }
    portEXIT_CRITICAL_ISR(&sonarMux);
}

PingResult sonarCollect(uint16_t* cm) {
    portENTER_CRITICAL(&sonarMux);
    bool rose = echoRose;
    bool fell = echoFell;
    uint32_t width = echoFallUs - echoRiseUs;
    portEXIT_CRITICAL(&sonarMux);
    if (!rose) {
        return PingResult::NoSensor;
    }
    if (!fell) {
        return PingResult::NoEcho;
    }
    uint32_t value = width / SONAR_US_PER_CM;
    if (value > SONAR_MAX_CM) {
        return PingResult::NoEcho;
    }
    *cm = static_cast<uint16_t>(value < 1 ? 1 : value);
    return PingResult::Echo;
}

void updateSonar(uint32_t now) {
    if (sonarState.lastPingMs != 0 && (now - sonarState.lastPingMs) < SONAR_INTERVAL_MS) {
        return;
    }
    sonarState.lastPingMs = now;

    if (sonarState.pending) {
        sonarState.pending = false;
        uint16_t cm = 0;
        PingResult res = sonarCollect(&cm);
        sonarState.sampleCount++;
        sonarState.last = res;
        sonarState.distanceCm = (res == PingResult::Echo) ? cm : 0;

        if (res == PingResult::NoSensor && state != State::SelfCheck &&
            (sonarState.lastNoSensorLogMs == 0 || (now - sonarState.lastNoSensorLogMs) >= 5000)) {
            sonarState.lastNoSensorLogMs = now;
            logEvent(LogLevel::Warn, "SONAR_NO_SENSOR", "echo never rose");
        }

        bool isNear = (res == PingResult::Echo) && cm < OBSTACLE_CM;
        bool isClear = (res != PingResult::Echo) || cm > OBSTACLE_CLEAR_CM;
        if (isNear) {
            if (sonarState.nearCount < 255) {
                sonarState.nearCount++;
            }
            sonarState.clearCount = 0;
        } else if (isClear) {
            if (sonarState.clearCount < 255) {
                sonarState.clearCount++;
            }
            sonarState.nearCount = 0;
        } else {
            sonarState.nearCount = 0;
            sonarState.clearCount = 0;
        }

        if (!sonarState.obstacle && sonarState.nearCount >= SONAR_CONFIRM) {
            sonarState.obstacle = true;
            obstacleSinceMs = now;
            logEvent(LogLevel::Info, "OBSTACLE", "cm=%u", static_cast<unsigned>(cm));
        } else if (sonarState.obstacle && sonarState.clearCount >= SONAR_CONFIRM) {
            sonarState.obstacle = false;
            logEvent(LogLevel::Info, "OBSTACLE_CLEAR", "clear");
        }
    }

    if (digitalRead(PIN_US_ECHO) == HIGH) {
        return;
    }
    portENTER_CRITICAL(&sonarMux);
    echoRose = false;
    echoFell = false;
    portEXIT_CRITICAL(&sonarMux);
    digitalWrite(PIN_US_TRIG, HIGH);
    delayMicroseconds(SONAR_TRIG_US);
    digitalWrite(PIN_US_TRIG, LOW);
    sonarState.pending = true;
}

bool sonarCloseNow() {
    return sonarState.nearCount >= SONAR_CONFIRM;
}

void enterError(const char* code) {
    if (state == State::Error || state == State::PowerOff) {
        return;
    }
    setState(State::Error);
    errorCode = code;
    errorFatal = (strcmp(code, "SELF_CHECK_FAIL") == 0);
    motorSnap(0, 0);
    setLedMode(LedMode::Error, 0);
    buzzerPlay(BuzzEvent::Error);
    logEvent(LogLevel::Error, code, "%s", errorText(code));
}

void enterPowerOff() {
    if (state == State::PowerOff) {
        return;
    }
    setState(State::PowerOff);
    motorSnap(0, 0);
    setLedMode(LedMode::Off, 0);
    buzzerPlay(BuzzEvent::PowerOff);
    logEvent(LogLevel::Info, "POWEROFF", "deep sleep, power switch to wake");
}

void enterWaitReady(uint32_t now, bool hold) {
    if (autoBlocked()) {
        hold = true;
    }
    setState(State::WaitReady);
    waitHold = hold;
    waitSince = now;
    motorSnap(0, 0);
    setLedMode(autoBlocked() ? LedMode::Blocked : LedMode::GreenBlink, 0);
    if (autoBlocked()) {
        buzzerPlay(BuzzEvent::Warning);
        logEvent(LogLevel::Warn, "AUTO_BLOCKED", "%s: only manual driving (remote MODE)", autoBlockReason());
    } else if (hold) {
        buzzerPlay(BuzzEvent::Warning);
        logEvent(LogLevel::Warn, "HOLD", "waiting for CONTINUE");
    } else {
        buzzerPlay(BuzzEvent::Start);
        logEvent(LogLevel::Info, "WAIT", "auto start in %lu ms", static_cast<unsigned long>(WAIT_READY_MS));
    }
}

void enterManual(uint32_t now) {
    (void)now;
    setState(State::Manual);
    motorSnap(0, 0);
    assist.step = AssistStep::Idle;
    remote.armed = false;
    setLedMode(LedMode::Manual, 0);
    buzzerPlay(BuzzEvent::Start);
    logEvent(LogLevel::Info, "MANUAL", "remote control, center the sticks to drive");
}

void leaveManual(uint32_t now) {
    motorSnap(0, 0);
    if (!USE_LINE_CAMERA) {
        assist.step = AssistStep::Idle;
        remote.armed = false;
        logEvent(LogLevel::Info, "MANUAL_STOP", "stopped, center the sticks to drive");
        return;
    }
    logEvent(LogLevel::Info, "MANUAL_END", "back to %s", errorFatal ? "SELF_CHECK_FAIL" : "WAIT_READY");
    if (errorFatal) {
        enterError("SELF_CHECK_FAIL");
    } else {
        enterWaitReady(now, true);
    }
}

void turnInPlace(bool toRight, int16_t pwm) {
    if (toRight) {
        motorRamp(pwm, static_cast<int16_t>(-pwm));
    } else {
        motorRamp(static_cast<int16_t>(-pwm), pwm);
    }
}

void avoidGo(AvoidStep step, uint32_t now) {
    avoid.step = step;
    avoid.stepMs = now;
    switch (step) {
        case AvoidStep::Stop:
        case AvoidStep::MeasureFirst:
        case AvoidStep::MeasureSecond:
            motorSnap(0, 0);
            avoid.lastSample = sonarState.sampleCount;
            break;
        case AvoidStep::Back:
            motorRamp(static_cast<int16_t>(-AVOID_PWM), static_cast<int16_t>(-AVOID_PWM));
            break;
        case AvoidStep::LookFirst:
            turnInPlace(AVOID_FIRST_RIGHT, AVOID_PWM);
            break;
        case AvoidStep::LookSecond:
            turnInPlace(!AVOID_FIRST_RIGHT, AVOID_PWM);
            break;
        case AvoidStep::TurnBack:
        case AvoidStep::TurnOut:
            turnInPlace(avoid.right, AVOID_PWM);
            break;
        case AvoidStep::Arc:
            avoid.sawLost = false;
            if (avoid.right) {
                motorRamp(AVOID_ARC_INNER_PWM, AVOID_ARC_OUTER_PWM);
            } else {
                motorRamp(AVOID_ARC_OUTER_PWM, AVOID_ARC_INNER_PWM);
            }
            break;
        case AvoidStep::Align:
            turnInPlace(avoid.right, AVOID_ALIGN_PWM);
            break;
    }
    logEvent(LogLevel::Info, "AVOID", "%s side=%c", avoidStepName(step), avoid.right ? 'R' : 'L');
}

void enterAvoid(uint32_t now) {
    if (avoid.lastDoneMs != 0 && (now - avoid.lastDoneMs) < AVOID_REPEAT_MS) {
        avoid.episodes++;
    } else {
        avoid.episodes = 1;
    }
    if (avoid.episodes > AVOID_MAX_EPISODES) {
        avoid.episodes = 0;
        avoid.lastDoneMs = 0;
        enterError("OBSTACLE_STUCK");
        return;
    }
    setState(State::ObstacleAvoid);
    avoid.retries = 0;
    avoid.right = AVOID_FIRST_RIGHT;
    avoid.firstCm = 0;
    avoid.secondCm = 0;
    setLedModeIfChanged(LedMode::Obstacle);
    avoidGo(AvoidStep::Stop, now);
}

void setFlash(bool on, const char* why) {
    if (on == flashOn) {
        return;
    }
    flashOn = on;
    logEvent(LogLevel::Info, "FLASH", "%s (%s)", on ? "on" : "off", why);
}

void enterMarkerStop(uint32_t stopMs, uint32_t now) {
    setState(State::MarkerStop);
    markerStopSince = now;
    markerStopMs = stopMs;
    motorSnap(0, 0);
    setLedMode(LedMode::GreenBlinkCount, LED_MARKER_BLINK_COUNT);
    if (stopMs == MARKER_HOLD) {
        logEvent(LogLevel::Info, "MARKER_HOLD", "waiting for CONTINUE");
    }
}

void handleMarker(int id, uint32_t now) {
    MarkerVerdict v = markerLog.classify(MARKER_RULES, NUM_MARKER_RULES, id, now, MARKER_REPEAT_MS);
    if (v != MarkerVerdict::Act) {
        char line[40];
        snprintf(line, sizeof(line), "SKIP:%d:%s\n", id, markerVerdictName(v));
        (void)udpSend(line);
        if (v == MarkerVerdict::Unknown) {
            logEvent(LogLevel::Info, "MARKER_UNKNOWN", "id=%d, driving past", id);
        }
        return;
    }
    const MarkerRule* rule = findMarkerRule(MARKER_RULES, NUM_MARKER_RULES, id);
    markerLog.accept(id, now);
    char ack[24];
    snprintf(ack, sizeof(ack), "ACK:%d\n", id);
    (void)udpSend(ack);
    buzzerPlay(BuzzEvent::Marker);
    setFlash(flashAfter(rule->flash, flashOn), "marker");
    logEvent(LogLevel::Info, "MARKER", "id=%d stop=%s flash=%s", id,
             rule->stopMs == 0 ? "no" : (rule->stopMs == MARKER_HOLD ? "hold" : "timed"), flashOn ? "on" : "off");
    if (state == State::Running && rule->stopMs != 0) {
        enterMarkerStop(rule->stopMs, now);
    }
}

void onMarker(int id, uint32_t now) {
    if (state == State::Running || state == State::Manual) {
        handleMarker(id, now);
    }
}

void enterRunning(uint32_t now) {
    bool fromAvoid = (state == State::ObstacleAvoid);
    setState(State::Running);
    applyRunningLed();
    drive.pid.reset();
    drive.lostGrace = false;
    drive.lostStopped = false;
    drive.seq = lineState.seq;
    if (fromAvoid) {
        avoid.lastDoneMs = now;
    }
    if (sonarState.obstacle && !fromAvoid) {
        obstacleSinceMs = now;
    }
    if (sonarState.obstacle) {
        enterAvoid(now);
    }
}

void updateRunning(uint32_t now) {
    if (sonarState.obstacle) {
        enterAvoid(now);
        return;
    }

    if (drive.seq != lineState.seq) {
        drive.seq = lineState.seq;
        LineSteer steer;
        if (!lineSteerError(lineState.pkt, LINE_LOOKAHEAD, LINE_CAM_INVERT, &steer)) {
            drive.pid.reset();
            if (!drive.lostGrace) {
                drive.lostGrace = true;
                drive.lostStopped = false;
                drive.lostSince = now;
                logEvent(LogLevel::Info, "LINE_GRACE", "lost, holding last command");
            }
        } else {
            if (drive.lostStopped) {
                logEvent(LogLevel::Info, "LINE_BACK", "line found after %lu ms",
                         static_cast<unsigned long>(now - drive.lostSince));
            }
            drive.lostGrace = false;
            drive.lostStopped = false;
            if ((lineState.lastMs - drive.lastMs) > PID_DT_MAX_MS) {
                drive.pid.reset();
            }
            drive.lastMs = lineState.lastMs;
            float u = drive.pid.update(pidConfig, steer);
            int32_t base = baseSpeedFor(steer.e, BASE_SPEED, TURN_SPEED, TURN_SLOW_ERR);
            int16_t left = 0;
            int16_t right = 0;
            mixDifferential(base, static_cast<int32_t>(lroundf(u)), autoShape, &left, &right);
            motorRamp(left, right);
        }
    }

    if (drive.lostGrace) {
        uint32_t lostFor = now - drive.lostSince;
        if (lostFor >= static_cast<uint32_t>(LINE_LOST_GRACE_MS) + LINE_LOST_WAIT_MS) {
            enterError("LINE_LOST");
        } else if (lostFor >= LINE_LOST_GRACE_MS && !drive.lostStopped) {
            drive.lostStopped = true;
            motorRamp(0, 0);
            logEvent(LogLevel::Warn, "LINE_WAIT", "no line, waiting %lu ms",
                     static_cast<unsigned long>(LINE_LOST_WAIT_MS));
        }
    }
}

void avoidOnLine(const LinePacket& p, uint32_t now) {
    if (avoid.step == AvoidStep::Arc) {
        if (!p.nearOk) {
            avoid.sawLost = true;
        } else if (avoid.sawLost && (now - avoid.stepMs) >= AVOID_ARC_MIN_MS) {
            avoidGo(AvoidStep::Align, now);
        }
        return;
    }
    if (avoid.step == AvoidStep::Align && lineAlongRobot(p, AVOID_ALIGN_TOL_PX, AVOID_ALIGN_CENTER_PX)) {
        logEvent(LogLevel::Info, "AVOID_DONE", "aligned near=%d far=%d", static_cast<int>(p.nearErr),
                 static_cast<int>(p.farErr));
        enterRunning(now);
    }
}

void avoidMeasure(uint16_t* minCm, uint32_t elapsed) {
    if (sonarState.sampleCount == avoid.lastSample) {
        return;
    }
    avoid.lastSample = sonarState.sampleCount;
    if (elapsed < AVOID_LOOK_SETTLE_MS) {
        return;
    }
    uint16_t cm = 0;
    if (sonarState.last == PingResult::Echo) {
        cm = sonarState.distanceCm;
    } else if (sonarState.last == PingResult::NoEcho) {
        cm = SONAR_MAX_CM + 1;
    }
    if (*minCm == 0 || cm < *minCm) {
        *minCm = cm;
    }
}

void avoidDecide(uint32_t now) {
    uint16_t first = avoid.firstCm;
    uint16_t second = avoid.secondCm;
    logEvent(LogLevel::Info, "AVOID_LOOK", "%s=%u cm, %s=%u cm", AVOID_FIRST_RIGHT ? "right" : "left",
             static_cast<unsigned>(first), AVOID_FIRST_RIGHT ? "left" : "right", static_cast<unsigned>(second));
    if (first < OBSTACLE_CM && second < OBSTACLE_CM) {
        enterError("OBSTACLE_STUCK");
        return;
    }
    if (second > first + AVOID_SIDE_MARGIN_CM) {
        avoid.right = !AVOID_FIRST_RIGHT;
        avoidGo(AvoidStep::Arc, now);
    } else {
        avoid.right = AVOID_FIRST_RIGHT;
        avoidGo(AvoidStep::TurnBack, now);
    }
}

void updateAvoid(uint32_t now) {
    uint32_t elapsed = now - avoid.stepMs;
    switch (avoid.step) {
        case AvoidStep::Stop:
            if (elapsed >= AVOID_STOP_MS) {
                avoidGo(AvoidStep::Back, now);
            }
            break;
        case AvoidStep::Back:
            if (elapsed >= AVOID_BACK_MS) {
                avoidGo(AvoidStep::LookFirst, now);
            }
            break;
        case AvoidStep::LookFirst:
            if (elapsed >= AVOID_TURN_OUT_MS) {
                avoid.firstCm = 0;
                avoidGo(AvoidStep::MeasureFirst, now);
            }
            break;
        case AvoidStep::MeasureFirst:
            avoidMeasure(&avoid.firstCm, elapsed);
            if (elapsed >= AVOID_LOOK_MS) {
                avoidGo(AvoidStep::LookSecond, now);
            }
            break;
        case AvoidStep::LookSecond:
            if (elapsed >= 2u * AVOID_TURN_OUT_MS) {
                avoid.secondCm = 0;
                avoidGo(AvoidStep::MeasureSecond, now);
            }
            break;
        case AvoidStep::MeasureSecond:
            avoidMeasure(&avoid.secondCm, elapsed);
            if (elapsed >= AVOID_LOOK_MS) {
                avoidDecide(now);
            }
            break;
        case AvoidStep::TurnBack:
            if (elapsed >= 2u * AVOID_TURN_OUT_MS) {
                avoidGo(AvoidStep::Arc, now);
            }
            break;
        case AvoidStep::TurnOut:
            if (elapsed >= AVOID_TURN_OUT_MS) {
                avoidGo(AvoidStep::Arc, now);
            }
            break;
        case AvoidStep::Arc:
            if (sonarCloseNow()) {
                if (avoid.retries >= AVOID_MAX_RETRIES) {
                    enterError("OBSTACLE_STUCK");
                    return;
                }
                avoid.retries++;
                logEvent(LogLevel::Warn, "AVOID_RETRY", "obstacle close on the arc, n=%u",
                         static_cast<unsigned>(avoid.retries));
                avoidGo(AvoidStep::TurnOut, now);
                return;
            }
            if (elapsed >= AVOID_ARC_MAX_MS) {
                enterError("LINE_LOST_AFTER_AVOID");
            }
            break;
        case AvoidStep::Align:
            if (elapsed >= AVOID_ALIGN_MAX_MS) {
                logEvent(LogLevel::Warn, "AVOID_ALIGN_TIMEOUT", "handing over to PID");
                enterRunning(now);
            }
            break;
    }
}

bool remoteLinked(uint32_t now) {
    return remote.lastMs != 0 && (now - remote.lastMs) < REMOTE_LINK_MS;
}

const char* assistStepName(AssistStep s) {
    switch (s) {
        case AssistStep::Idle:
            return "IDLE";
        case AssistStep::Settle:
            return "STOP";
        case AssistStep::Back:
            return "BACK";
        case AssistStep::TurnSide:
            return "TURN_SIDE";
        case AssistStep::MeasureSide:
            return "LOOK";
        case AssistStep::TurnOther:
            return "TURN_OTHER";
        case AssistStep::MeasureOther:
            return "LOOK_2";
        case AssistStep::TurnFace:
            return "BLOCKED";
        case AssistStep::SideOut:
            return "SIDE_OUT";
        case AssistStep::TurnFwd:
            return "TURN_FWD";
        case AssistStep::Pass:
            return "PASS";
        case AssistStep::TurnIn:
            return "TURN_IN";
        case AssistStep::SideBack:
            return "SIDE_BACK";
        case AssistStep::TurnHeading:
            return "TURN_HEAD";
        case AssistStep::TestDrive:
            return "TEST_DRIVE";
        case AssistStep::TestTurn:
            return "TEST_TURN";
    }
    return "?";
}

bool assistActive() {
    return assist.step != AssistStep::Idle;
}

void assistGo(AssistStep step, uint32_t now) {
    assist.step = step;
    assist.stepMs = now;
    assist.settling = false;
    assist.durMs = 0;
    const int16_t d = ASSIST_DRIVE_PWM;
    switch (step) {
        case AssistStep::Idle:
        case AssistStep::Settle:
            motorRamp(0, 0);
            break;
        case AssistStep::MeasureSide:
        case AssistStep::MeasureOther:
            motorRamp(0, 0);
            assist.freeCm = 0;
            assist.durMs = ASSIST_MEASURE_MS;
            break;
        case AssistStep::Back:
            motorRamp(static_cast<int16_t>(-d), static_cast<int16_t>(-d));
            assist.durMs = assist.backMs;
            break;
        case AssistStep::TurnSide:
            turnInPlace(assist.right, ASSIST_TURN_PWM);
            assist.durMs = assist.turn90Ms;
            break;
        case AssistStep::TurnOther:
            turnInPlace(!assist.right, ASSIST_TURN_PWM);
            assist.durMs = 2 * assist.turn90Ms;
            break;
        case AssistStep::TurnFace:
            turnInPlace(!assist.right, ASSIST_TURN_PWM);
            assist.durMs = assist.turn90Ms;
            break;
        case AssistStep::SideOut:
        case AssistStep::SideBack:
            motorRamp(d, d);
            assist.durMs = assist.sideMs;
            break;
        case AssistStep::TurnFwd:
        case AssistStep::TurnIn:
            turnInPlace(!assist.right, ASSIST_TURN_PWM);
            assist.durMs = assist.turn90Ms;
            break;
        case AssistStep::Pass:
            motorRamp(d, d);
            assist.durMs = assist.passMs;
            break;
        case AssistStep::TurnHeading:
            turnInPlace(assist.right, ASSIST_TURN_PWM);
            assist.durMs = assist.turn90Ms;
            break;
        case AssistStep::TestDrive:
            motorRamp(d, d);
            break;
        case AssistStep::TestTurn:
            turnInPlace(true, ASSIST_TURN_PWM);
            break;
    }
    assist.lastSample = sonarState.sampleCount;
    if (step != AssistStep::Idle) {
        logEvent(LogLevel::Info, "ASSIST", "%s side=%c %lu ms", assistStepName(step), assist.right ? 'R' : 'L',
                 static_cast<unsigned long>(assist.durMs));
    }
}

void assistEnd(const char* why, bool warn) {
    assist.step = AssistStep::Idle;
    motorRamp(0, 0);
    remote.armed = false;
    if (warn) {
        buzzerPlay(BuzzEvent::Warning);
    }
    logEvent(warn ? LogLevel::Warn : LogLevel::Info, "ASSIST_END", "%s, center the sticks", why);
}

void assistStart(uint32_t now) {
    AssistGeom g;
    g.robotWidthCm = ROBOT_WIDTH_CM;
    g.robotLengthCm = ROBOT_LENGTH_CM;
    g.obstWidthCm = ASSIST_OBST_WIDTH_CM;
    g.obstDepthCm = ASSIST_OBST_DEPTH_CM;
    g.marginCm = ASSIST_MARGIN_CM;
    g.gapCm = (sonarState.last == PingResult::Echo) ? static_cast<float>(sonarState.distanceCm)
                                                    : static_cast<float>(OBSTACLE_CM);
    AssistPlan p = planAssist(g);
    assist.backMs = legMs(p.backCm, ASSIST_SPEED_CM_S);
    assist.sideMs = legMs(p.sideCm, ASSIST_SPEED_CM_S);
    assist.passMs = legMs(p.passCm, ASSIST_SPEED_CM_S);
    assist.turn90Ms = legMs(90.0f, ASSIST_TURN_DEG_S);
    assist.sideFreeCm = p.sideFreeCm;
    assist.right = ASSIST_FIRST_RIGHT;
    buzzerPlay(BuzzEvent::Marker);
    logEvent(LogLevel::Info, "ASSIST_START", "gap %.0f cm: back %.0f side %.0f pass %.0f cm, need %.0f cm free",
             g.gapCm, p.backCm, p.sideCm, p.passCm, p.sideFreeCm);
    assistGo(AssistStep::Settle, now);
}

void assistTest(bool turn, uint32_t ms, uint32_t now) {
    assist.right = true;
    assistGo(turn ? AssistStep::TestTurn : AssistStep::TestDrive, now);
    assist.durMs = ms;
}

void assistMeasure(uint32_t elapsed) {
    if (sonarState.sampleCount == assist.lastSample) {
        return;
    }
    assist.lastSample = sonarState.sampleCount;
    if (elapsed < AVOID_LOOK_SETTLE_MS) {
        return;
    }
    uint16_t cm = 0;
    if (sonarState.last == PingResult::Echo) {
        cm = sonarState.distanceCm;
    } else if (sonarState.last == PingResult::NoEcho) {
        cm = SONAR_MAX_CM + 1;
    }
    if (assist.freeCm == 0 || cm < assist.freeCm) {
        assist.freeCm = cm;
    }
}

void assistNext(uint32_t now) {
    bool sideFree = assist.freeCm >= assist.sideFreeCm;
    switch (assist.step) {
        case AssistStep::Idle:
            break;
        case AssistStep::Settle:
            assistGo(assist.backMs > 0 ? AssistStep::Back : AssistStep::TurnSide, now);
            break;
        case AssistStep::Back:
            assistGo(AssistStep::TurnSide, now);
            break;
        case AssistStep::TurnSide:
            assistGo(AssistStep::MeasureSide, now);
            break;
        case AssistStep::MeasureSide:
            logEvent(LogLevel::Info, "ASSIST_LOOK", "%s free %u cm (need %.0f)", assist.right ? "right" : "left",
                     static_cast<unsigned>(assist.freeCm), assist.sideFreeCm);
            assistGo(sideFree ? AssistStep::SideOut : AssistStep::TurnOther, now);
            break;
        case AssistStep::TurnOther:
            assist.right = !assist.right;
            assistGo(AssistStep::MeasureOther, now);
            break;
        case AssistStep::MeasureOther:
            logEvent(LogLevel::Info, "ASSIST_LOOK", "%s free %u cm (need %.0f)", assist.right ? "right" : "left",
                     static_cast<unsigned>(assist.freeCm), assist.sideFreeCm);
            assistGo(sideFree ? AssistStep::SideOut : AssistStep::TurnFace, now);
            break;
        case AssistStep::TurnFace:
            assistEnd("blocked on both sides", true);
            break;
        case AssistStep::SideOut:
            assistGo(AssistStep::TurnFwd, now);
            break;
        case AssistStep::TurnFwd:
            assistGo(AssistStep::Pass, now);
            break;
        case AssistStep::Pass:
            assistGo(AssistStep::TurnIn, now);
            break;
        case AssistStep::TurnIn:
            assistGo(AssistStep::SideBack, now);
            break;
        case AssistStep::SideBack:
            assistGo(AssistStep::TurnHeading, now);
            break;
        case AssistStep::TurnHeading:
            assistEnd("around the obstacle", false);
            break;
        case AssistStep::TestDrive:
        case AssistStep::TestTurn:
            logEvent(LogLevel::Info, "TEST_DONE", "%s %lu ms: measure it on the floor",
                     assist.step == AssistStep::TestTurn ? "turned right" : "drove forward",
                     static_cast<unsigned long>(assist.durMs));
            assistEnd("test done", false);
            break;
    }
}

void updateAssist(uint32_t now) {
    uint32_t elapsed = now - assist.stepMs;
    AssistStep s = assist.step;
    if (s == AssistStep::MeasureSide || s == AssistStep::MeasureOther) {
        assistMeasure(elapsed);
    }
    if (!assist.settling) {
        bool driving = (s == AssistStep::SideOut || s == AssistStep::Pass || s == AssistStep::SideBack);
        if (driving && sonarCloseNow()) {
            assistEnd("something in the way", true);
            return;
        }
        if (elapsed < assist.durMs) {
            return;
        }
        assist.settling = true;
        assist.settleMs = now;
        motorRamp(0, 0);
        return;
    }
    if ((now - assist.settleMs) >= ASSIST_SETTLE_MS) {
        assistNext(now);
    }
}

void setAssist(bool on) {
    assistOn = on;
    if (!on && assistActive()) {
        assistEnd("assist off", false);
    }
    buzzerPlay(on ? BuzzEvent::Start : BuzzEvent::Warning);
    logEvent(LogLevel::Info, "ASSIST_MODE", "%s", on ? "on: brake and go around" : "off: sonar ignored");
}

void updateManual(uint32_t now) {
    if (!remoteLinked(now)) {
        if (assistActive()) {
            assist.step = AssistStep::Idle;
        }
        if (remote.armed || motorLeft.target != 0 || motorRight.target != 0) {
            motorSnap(0, 0);
            remote.armed = false;
            logEvent(LogLevel::Warn, "REMOTE_LOST", "stopped, center the sticks after reconnect");
        }
        setLedModeIfChanged(LedMode::ManualLost);
        return;
    }
    setLedModeIfChanged(LedMode::Manual);
    if (assistActive()) {
        updateAssist(now);
        return;
    }
    const remote_link::Control& c = remote.ctl;
    if (!remote.armed) {
        if (abs(c.throttle) <= MANUAL_ARM_PCT && abs(c.turn) <= MANUAL_ARM_PCT) {
            remote.armed = true;
            logEvent(LogLevel::Info, "MANUAL_ARMED", "sticks centered, driving");
        }
        return;
    }
    uint8_t level = remote_link::speedLevel(c.flags);
    int32_t floorPct = (level == 0) ? MANUAL_CREEP_PCT : 0;
    int32_t fwd = forwardLimitPct(sonarState.last == PingResult::Echo, sonarState.distanceCm, OBSTACLE_CM,
                                  MANUAL_SLOW_CM, floorPct);
    if (assistOn) {
        bool echo = sonarState.last == PingResult::Echo;
        fwd = forwardLimitPct(echo, sonarState.distanceCm, ASSIST_START_CM, MANUAL_SLOW_CM, ASSIST_CREEP_PCT);
        if (c.throttle > MANUAL_ARM_PCT) {
            lastForwardMs = now;
        }
        if (sonarState.sampleCount != assistNearSample) {
            assistNearSample = sonarState.sampleCount;
            bool near = echo && sonarState.distanceCm <= ASSIST_START_CM;
            assistNearReads = near ? static_cast<uint8_t>(assistNearReads < 255 ? assistNearReads + 1 : 255) : 0;
        }
        if (assistNearReads >= ASSIST_START_READS || sonarState.obstacle) {
            fwd = 0;
            if (lastForwardMs != 0 && (now - lastForwardMs) < ASSIST_TRIGGER_MS) {
                lastForwardMs = 0;
                assistNearReads = 0;
                assistStart(now);
                return;
            }
        }
    } else if (!MANUAL_SONAR_LIMIT) {
        fwd = 100;
    } else if (sonarState.obstacle && fwd > floorPct) {
        fwd = floorPct;
    }
    int16_t left = 0;
    int16_t right = 0;
    manualMix(c.throttle, c.turn, MANUAL_SPEED[level], MANUAL_TURN[level], fwd, manualShape, &left, &right);
    motorRampSoft(left, right);
}

void updateArc(uint32_t now) {
    bool linked = remote.started && remoteLinked(now);
    bool held = linked && (remote.ctl.flags & remote_link::CONTROL_ARC) != 0;
    bool allowed = state != State::SelfCheck && state != State::PowerOff;
    if (linked && !held) {
        arc.needRelease = false;
    }
    if (arc.on) {
        const char* why = nullptr;
        if (!linked) {
            why = "remote lost";
        } else if (!held) {
            why = "released";
        } else if (!allowed) {
            why = stateName(state);
        } else if ((now - arc.onMs) >= ARC_MAX_ON_MS) {
            why = "time limit";
        }
        if (why != nullptr) {
            arcWrite(false);
            arc.on = false;
            arc.offMs = now;
            if (held || !linked) {
                arc.needRelease = true;
            }
            logEvent(LogLevel::Info, "ARC_OFF", "%s after %lu ms", why, static_cast<unsigned long>(now - arc.onMs));
        }
        return;
    }
    if (held && allowed && !arc.needRelease && (now - arc.offMs) >= ARC_COOLDOWN_MS) {
        arcWrite(true);
        arc.on = true;
        arc.onMs = now;
        logEvent(LogLevel::Info, "ARC_ON", "max %lu ms", static_cast<unsigned long>(ARC_MAX_ON_MS));
    }
}

void recordStatus(const char* comp, bool ok, const char* detail) {
    char line[STATUS_LINE_LEN];
    snprintf(line, sizeof(line), "STATUS:%s:%s:%s\n", comp, ok ? "OK" : "FAIL", detail);
    Serial.print(line);
    if (selfRun.statusCount < STATUS_SLOTS) {
        snprintf(selfRun.statusLines[selfRun.statusCount], STATUS_LINE_LEN, "%s", line);
        selfRun.statusCount++;
    }
    if (selfRun.statusFlushed) {
        (void)udpSend(line);
    }
}

void recordFatal(const char* comp, const char* detail) {
    recordStatus(comp, false, detail);
    selfRun.anyFail = true;
    logEvent(LogLevel::Error, "SELF_CHECK_FAIL", "%s:%s", comp, detail);
}

void flushStatusRaw() {
    for (uint8_t i = 0; i < selfRun.statusCount; i++) {
        (void)udpSend(selfRun.statusLines[i]);
    }
}

void selfGo(SelfStep next, uint32_t now) {
    selfRun.step = next;
    selfRun.stepStartMs = now;
    selfRun.armed = false;
}

void formatIp(const IPAddress& ip, char* out, size_t cap) {
    snprintf(out, cap, "%u.%u.%u.%u",
             static_cast<unsigned>(ip[0]), static_cast<unsigned>(ip[1]),
             static_cast<unsigned>(ip[2]), static_cast<unsigned>(ip[3]));
}

void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    (void)info;
    if (data == nullptr || len <= 0 || static_cast<size_t>(len) > remote_link::MAX_LEN) {
        return;
    }
    portENTER_CRITICAL(&remoteMux);
    memcpy(remoteRxBuf, data, static_cast<size_t>(len));
    remoteRxLen = static_cast<size_t>(len);
    remoteRxReady = true;
    portEXIT_CRITICAL(&remoteMux);
}

void startEspNow() {
    if (remote.started) {
        return;
    }
    if (esp_now_init() != ESP_OK) {
        logEvent(LogLevel::Warn, "ESPNOW", "init failed, no remote");
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = 0;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        logEvent(LogLevel::Warn, "ESPNOW", "peer failed, no remote");
        esp_now_deinit();
        return;
    }
    remote.started = true;
    logEvent(LogLevel::Info, "ESPNOW", "remote link up, group 0x%02X", static_cast<unsigned>(REMOTE_GROUP));
}

void parkRadio() {
    WiFi.setAutoReconnect(false);
    WiFi.disconnect(false, false);
    wifiRadioReady = false;
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    logEvent(LogLevel::Warn, "WIFI_PARKED", "no router, channel %u for the remote only",
             static_cast<unsigned>(ESPNOW_CHANNEL));
}

void handleCommand(const char* line, uint32_t now);

void onRemotePresses(const remote_link::PressTracker::Edges& e, uint32_t now) {
    if (e.flash) {
        setFlash(!flashOn, "remote");
    }
    if (e.mode) {
        if (!USE_LINE_CAMERA && state == State::Manual) {
            setAssist(!assistOn);
        } else if (state == State::Manual) {
            leaveManual(now);
        } else if (state == State::WaitReady || state == State::Running || state == State::MarkerStop ||
                   state == State::ObstacleAvoid || state == State::Error) {
            enterManual(now);
        } else {
            logEvent(LogLevel::Warn, "MANUAL_IGNORED", "%s", stateName(state));
        }
    }
    if (e.stop) {
        if (state == State::Manual) {
            leaveManual(now);
        } else {
            handleCommand("STOP", now);
        }
    }
    if (e.cont) {
        handleCommand("CONTINUE", now);
    }
}

void pollRemote(uint32_t now) {
    if (!remote.started) {
        return;
    }
    uint8_t buf[remote_link::MAX_LEN];
    size_t len = 0;
    portENTER_CRITICAL(&remoteMux);
    bool ready = remoteRxReady;
    if (ready) {
        len = remoteRxLen;
        memcpy(buf, remoteRxBuf, len);
        remoteRxReady = false;
    }
    portEXIT_CRITICAL(&remoteMux);

    if (ready) {
        remote_link::Control c;
        if (remote_link::decodeControl(buf, len, REMOTE_GROUP, &c)) {
            if (!remoteLinked(now)) {
                remote.presses.forget();
                logEvent(LogLevel::Info, "REMOTE", "linked, battery %u mV", static_cast<unsigned>(c.battMv));
            }
            remote.lastMs = now;
            remote.ctl = c;
            remote_link::PressTracker::Edges e = remote.presses.update(c);
            onRemotePresses(e, now);
        }
    }

    if ((now - remote.lastStatusMs) >= REMOTE_STATUS_MS) {
        remote.lastStatusMs = now;
        remote_link::Status s = {};
        s.group = REMOTE_GROUP;
        s.state = wireState(state);
        s.markers = static_cast<uint8_t>(markerLog.handled > 255 ? 255 : markerLog.handled);
        s.lastMarker = static_cast<int16_t>(markerLog.lastId);
        uint8_t f = 0;
        if (state == State::Manual) {
            f |= remote_link::STATUS_MANUAL;
        }
        if (autoBlocked() || errorFatal) {
            f |= remote_link::STATUS_AUTO_BLOCKED;
        }
        if (wifiUp) {
            f |= remote_link::STATUS_WIFI;
        }
        if (laptopFresh(now)) {
            f |= remote_link::STATUS_LAPTOP;
        }
        if (lineState.any && (now - lineState.lastMs) <= UART_TIMEOUT_MS && !lineState.pkt.fault) {
            f |= remote_link::STATUS_LINE;
        }
        if (sonarState.obstacle) {
            f |= remote_link::STATUS_OBSTACLE;
        }
        if (remoteLinked(now)) {
            f |= remote_link::STATUS_REMOTE;
        }
        if (remote.armed) {
            f |= remote_link::STATUS_ARMED;
        }
        s.flags = f;
        uint8_t f2 = 0;
        if (flashOn) {
            f2 |= remote_link::STATUS2_FLASH;
        }
        if (arc.on) {
            f2 |= remote_link::STATUS2_ARC;
        }
        if (arc.needRelease && !arc.on) {
            f2 |= remote_link::STATUS2_ARC_LOCK;
        }
        if (!avoid.right) {
            f2 |= remote_link::STATUS2_AVOID_LEFT;
        }
        s.flags2 = f2;
        s.sonarCm = (sonarState.last == PingResult::Echo) ? sonarState.distanceCm : remote_link::SONAR_NONE;
        s.leftPct = static_cast<int8_t>((static_cast<int32_t>(motorLeft.actual) * 100) / MAX_PWM);
        s.rightPct = static_cast<int8_t>((static_cast<int32_t>(motorRight.actual) * 100) / MAX_PWM);
        char detail[remote_link::DETAIL_LEN + 1] = "";
        if (state == State::Error) {
            snprintf(detail, sizeof(detail), "%s", errorCode);
        } else if (state == State::ObstacleAvoid) {
            snprintf(detail, sizeof(detail), "%s %c", avoidStepName(avoid.step), avoid.right ? 'R' : 'L');
        } else if (state == State::WaitReady) {
            snprintf(detail, sizeof(detail), "%s", autoBlocked() ? autoBlockReason() : (waitHold ? "HOLD" : "AUTO"));
        } else if (state == State::Manual) {
            if (assistActive()) {
                snprintf(detail, sizeof(detail), "AVOID %s %c", assistStepName(assist.step), assist.right ? 'R' : 'L');
            } else if (!remote.armed) {
                snprintf(detail, sizeof(detail), "%s", "CENTER STICKS");
            } else {
                snprintf(detail, sizeof(detail), "%s", assistOn ? "ASSIST ON" : "assist off");
            }
        } else if (state == State::MarkerStop) {
            snprintf(detail, sizeof(detail), "id %d%s", markerLog.lastId, markerStopMs == MARKER_HOLD ? " HOLD" : "");
        }
        snprintf(s.detail, sizeof(s.detail), "%s", detail);
        uint8_t out[remote_link::MAX_LEN];
        size_t n = remote_link::encodeStatus(s, out, sizeof(out));
        if (n > 0) {
            (void)esp_now_send(BROADCAST_MAC, out, n);
        }
    }
}

void updateSelfCheck(uint32_t now) {
    for (int guard = 0; guard < 12 && state == State::SelfCheck; guard++) {
        bool advanced = false;
        uint32_t inStep = now - selfRun.stepStartMs;
        switch (selfRun.step) {
            case SelfStep::Serial:
                recordStatus("serial", true, "115200");
                selfGo(SelfStep::LedGreen, now);
                advanced = true;
                break;
            case SelfStep::LedGreen:
                if (!selfRun.armed) {
                    selfRun.armed = true;
                    setLedMode(LedMode::GreenSolid, 0);
                }
                if (inStep >= LED_FAST_ON_MS) {
                    selfGo(SelfStep::LedRed, now);
                    advanced = true;
                }
                break;
            case SelfStep::LedRed:
                if (!selfRun.armed) {
                    selfRun.armed = true;
                    setLedMode(LedMode::Error, 0);
                }
                if (inStep >= LED_FAST_ON_MS) {
                    setLedMode(LedMode::Off, 0);
                    recordStatus("led", true, "blink");
                    selfGo(SelfStep::Buzzer, now);
                    advanced = true;
                }
                break;
            case SelfStep::Buzzer:
                if (!selfRun.armed) {
                    selfRun.armed = true;
                    buzzerPlay(BuzzEvent::SelfCheck);
                    break;
                }
                if (buzzerIsIdle()) {
                    recordStatus("buzzer", true, "beep");
                    selfGo(SelfStep::Sonar, now);
                    advanced = true;
                }
                break;
            case SelfStep::Sonar:
                if (!selfRun.armed) {
                    selfRun.armed = true;
                    selfRun.sonarLastCount = sonarState.sampleCount;
                    selfRun.sonarSamples = 0;
                    selfRun.sonarAlive = false;
                    selfRun.sonarEcho = false;
                    selfRun.sonarMinCm = 0xFFFF;
                }
                if (sonarState.sampleCount != selfRun.sonarLastCount) {
                    selfRun.sonarLastCount = sonarState.sampleCount;
                    selfRun.sonarSamples++;
                    if (sonarState.last != PingResult::NoSensor) {
                        selfRun.sonarAlive = true;
                    }
                    if (sonarState.last == PingResult::Echo) {
                        selfRun.sonarEcho = true;
                        if (sonarState.distanceCm < selfRun.sonarMinCm) {
                            selfRun.sonarMinCm = sonarState.distanceCm;
                        }
                    }
                }
                if (selfRun.sonarSamples >= SELF_SONAR_PINGS || inStep >= 2000) {
                    char detail[24];
                    if (!selfRun.sonarAlive) {
                        recordFatal("sonar", "no_sensor");
                    } else if (selfRun.sonarEcho) {
                        snprintf(detail, sizeof(detail), "cm=%u", static_cast<unsigned>(selfRun.sonarMinCm));
                        recordStatus("sonar", true, detail);
                    } else {
                        recordStatus("sonar", true, "no_echo");
                    }
                    selfGo(SelfStep::Wifi, now);
                    advanced = true;
                }
                break;
            case SelfStep::Wifi:
                if (!selfRun.armed) {
                    selfRun.armed = true;
                    WiFi.mode(WIFI_STA);
                    WiFi.setSleep(false);
                    WiFi.setHostname("sledynamics");
                    if (!udpReady && udp.begin(UDP_LOCAL_PORT)) {
                        udpReady = true;
                    }
                    if (WIFI_SSID[0] == '\0') {
                        startEspNow();
                        parkRadio();
                        autoBlockedWifi = true;
                        recordStatus("wifi", false, "no_ssid");
                        selfGo(SelfStep::Hello, now);
                        advanced = true;
                        break;
                    }
                    WiFi.setAutoReconnect(true);
                    WiFi.begin(WIFI_SSID, WIFI_PASS);
                    startEspNow();
                    lastWifiBeginMs = now;
                    wifiRadioReady = true;
                }
                if (WiFi.status() == WL_CONNECTED) {
                    wifiUp = true;
                    wifiDownSince = 0;
                    flushLogRing();
                    char ipText[24];
                    formatIp(WiFi.localIP(), ipText, sizeof(ipText));
                    char detail[40];
                    snprintf(detail, sizeof(detail), "%s ch=%u", ipText, static_cast<unsigned>(WiFi.channel()));
                    recordStatus("wifi", true, detail);
                    selfGo(SelfStep::Hello, now);
                    advanced = true;
                } else if (inStep >= WIFI_CONNECT_TIMEOUT_MS) {
                    parkRadio();
                    autoBlockedWifi = true;
                    recordStatus("wifi", false, "timeout");
                    selfGo(SelfStep::Hello, now);
                    advanced = true;
                }
                break;
            case SelfStep::Hello:
                if (!selfRun.statusFlushed) {
                    flushStatusRaw();
                    selfRun.statusFlushed = true;
                }
                if (!wifiUp) {
                    recordStatus("hello", false, "no_wifi");
                    selfGo(SelfStep::Line, now);
                    advanced = true;
                    break;
                }
                if (laptopAck) {
                    recordStatus("hello", true, "ack");
                    selfGo(SelfStep::Line, now);
                    advanced = true;
                    break;
                }
                if (selfRun.helloSent < HELLO_TRIES) {
                    if (selfRun.helloSent == 0 || (now - selfRun.helloLastMs) >= HELLO_INTERVAL_MS) {
                        (void)udpSend("HELLO\n");
                        selfRun.helloSent++;
                        selfRun.helloLastMs = now;
                    }
                } else if ((now - selfRun.helloLastMs) >= HELLO_INTERVAL_MS) {
                    autoBlockedLaptop = true;
                    recordStatus("hello", false, "no_ack");
                    selfGo(SelfStep::Line, now);
                    advanced = true;
                }
                break;
            case SelfStep::Line:
                if (!USE_LINE_CAMERA) {
                    recordStatus("line", true, "off");
                    selfGo(SelfStep::Markers, now);
                    advanced = true;
                    break;
                }
                if (lineState.any && (now - lineState.lastMs) <= UART_TIMEOUT_MS) {
                    if (lineState.pkt.fault) {
                        recordFatal("line", "nocam");
                    } else {
                        recordStatus("line", true, lineState.pkt.lost ? "packet_lost" : "packet_line");
                    }
                    selfGo(SelfStep::Markers, now);
                    advanced = true;
                } else if (inStep >= SELF_LINE_WAIT_MS) {
                    recordFatal("line", "timeout");
                    selfGo(SelfStep::Markers, now);
                    advanced = true;
                }
                break;
            case SelfStep::Markers:
                if (markerRulesValid(MARKER_RULES, NUM_MARKER_RULES)) {
                    char detail[24];
                    snprintf(detail, sizeof(detail), "rules=%d", NUM_MARKER_RULES);
                    recordStatus("markers", true, detail);
                } else {
                    recordFatal("markers", "duplicate_or_negative_id");
                }
                selfGo(SelfStep::Done, now);
                advanced = true;
                break;
            case SelfStep::Done:
                if (selfRun.anyFail) {
                    enterError("SELF_CHECK_FAIL");
                } else if (!USE_LINE_CAMERA) {
                    enterManual(now);
                } else {
                    lineMonitorArmed = true;
                    enterWaitReady(now, stopAfterCheck);
                }
                break;
        }
        if (!advanced) {
            break;
        }
    }
}

void updateMission(uint32_t now) {
    if (state == State::SelfCheck) {
        updateSelfCheck(now);
        return;
    }

    if ((state == State::Running || state == State::ObstacleAvoid) &&
        sonarState.obstacle &&
        (now - obstacleSinceMs) >= OBSTACLE_STUCK_MS) {
        enterError("OBSTACLE_STUCK");
        return;
    }

    if (state == State::WaitReady && !waitHold && (now - waitSince) >= WAIT_READY_MS) {
        enterRunning(now);
    }

    if (state == State::Running) {
        updateRunning(now);
    } else if (state == State::MarkerStop) {
        if (markerStopMs != MARKER_HOLD && (now - markerStopSince) >= markerStopMs) {
            enterRunning(now);
        }
    } else if (state == State::ObstacleAvoid) {
        updateAvoid(now);
    } else if (state == State::Manual) {
        updateManual(now);
    }
}

bool parseIntField(const char* text, char stop, long* value, const char** rest) {
    char* end = nullptr;
    long v = strtol(text, &end, 10);
    if (end == text || end == nullptr || *end != stop) {
        return false;
    }
    *value = v;
    if (rest != nullptr) {
        *rest = (*end == '\0') ? end : end + 1;
    }
    return true;
}

void rebootNow() {
    motorSnap(0, 0);
    logEvent(LogLevel::Info, "REBOOT", "restarting");
    Serial.flush();
    delay(100);
    esp_restart();
}

void handleCommand(const char* line, uint32_t now) {
    if (strcmp(line, "HELLO_ACK") == 0) {
        laptopAck = true;
        return;
    }
    if (strcmp(line, "PING") == 0) {
        return;
    }
    if (strncmp(line, "TEST:DRIVE:", 11) == 0 || strncmp(line, "TEST:TURN:", 10) == 0) {
        bool turn = line[5] == 'T';
        long ms = 0;
        if (state != State::Manual || !remoteLinked(now)) {
            logEvent(LogLevel::Warn, "TEST_IGNORED", "manual with the remote on only");
        } else if (parseIntField(line + (turn ? 10 : 11), '\0', &ms, nullptr) && ms >= 100 && ms <= 5000) {
            assistTest(turn, static_cast<uint32_t>(ms), now);
        } else {
            logEvent(LogLevel::Warn, "TEST_IGNORED", "time 100..5000 ms");
        }
        return;
    }
    if (strcmp(line, "FLASH:ON") == 0) {
        setFlash(true, "command");
        return;
    }
    if (strcmp(line, "FLASH:OFF") == 0) {
        setFlash(false, "command");
        return;
    }
    if (strcmp(line, "FLASH:TOGGLE") == 0) {
        setFlash(!flashOn, "command");
        return;
    }
    if (strncmp(line, "MARKER:", 7) == 0) {
        long id = 0;
        if (parseIntField(line + 7, '\0', &id, nullptr) && id >= 0 && id < 100000) {
            onMarker(static_cast<int>(id), now);
        }
        return;
    }
    if (strcmp(line, "CONTINUE") == 0) {
        if (state == State::WaitReady) {
            if (autoBlocked()) {
                buzzerPlay(BuzzEvent::Warning);
                logEvent(LogLevel::Warn, "AUTO_BLOCKED", "%s: CONTINUE ignored, only manual", autoBlockReason());
            } else {
                enterRunning(now);
            }
        } else if (state == State::MarkerStop) {
            enterRunning(now);
        } else if (state == State::Error) {
            if (errorFatal) {
                logEvent(LogLevel::Warn, "CONTINUE_IGNORED", "%s needs REBOOT", errorCode);
            } else {
                logEvent(LogLevel::Info, "ERROR_CLEARED", "%s", errorCode);
                enterWaitReady(now, true);
            }
        }
        return;
    }
    if (strcmp(line, "STOP") == 0) {
        if (state == State::SelfCheck) {
            stopAfterCheck = true;
            logEvent(LogLevel::Info, "STOP", "hold after self-check");
            return;
        }
        if (state == State::Manual) {
            leaveManual(now);
            return;
        }
        if (state == State::WaitReady || state == State::Running ||
            state == State::MarkerStop || state == State::ObstacleAvoid) {
            enterWaitReady(now, true);
        }
        return;
    }
    if (strcmp(line, "POWEROFF") == 0) {
        enterPowerOff();
        return;
    }
    if (strcmp(line, "REBOOT") == 0) {
        rebootNow();
        return;
    }
    logEvent(LogLevel::Debug, "CMD_UNKNOWN", "%s", line);
}

void handleCommandBuffer(char* buf, int n, uint32_t now) {
    int start = 0;
    for (int i = 0; i <= n; i++) {
        if (i < n && buf[i] != '\n') {
            continue;
        }
        buf[i] = '\0';
        char* line = buf + start;
        size_t len = strlen(line);
        if (len > 0 && line[len - 1] == '\r') {
            line[len - 1] = '\0';
        }
        if (line[0] != '\0') {
            handleCommand(line, now);
        }
        start = i + 1;
    }
}

void noteLaptop(const IPAddress& ip, uint32_t now) {
    laptopIp = ip;
    laptopKnown = true;
    laptopLastMs = now;
    if (autoBlockedLaptop && wifiUp) {
        autoBlockedLaptop = false;
        logEvent(LogLevel::Info, "LAPTOP_FOUND", "auto driving allowed");
        if (state == State::WaitReady) {
            enterWaitReady(now, true);
        }
    }
}

void pollUdp(uint32_t now) {
    if (!udpReady) {
        return;
    }
    int packetSize = udp.parsePacket();
    if (packetSize <= 0) {
        return;
    }
    noteLaptop(udp.remoteIP(), now);

    char buf[LOG_BUFFER_SIZE];
    int n = udp.read(buf, sizeof(buf) - 1);
    if (n < 0) {
        n = 0;
    }
    buf[n] = '\0';
    udp.clear();
    handleCommandBuffer(buf, n, now);
}

void pollSerialCommands(uint32_t now) {
    while (Serial.available() > 0) {
        int raw = Serial.read();
        if (raw < 0) {
            break;
        }
        if (raw == '\n' || raw == '\r') {
            if (serialCmdLen > 0) {
                serialCmdBuf[serialCmdLen] = '\0';
                serialCmdLen = 0;
                handleCommand(serialCmdBuf, now);
            }
            continue;
        }
        if (serialCmdLen < sizeof(serialCmdBuf) - 1) {
            serialCmdBuf[serialCmdLen++] = static_cast<char>(raw);
        }
    }
}

void warnMalformed(uint32_t now) {
    if (lastMalformedMs != 0 && (now - lastMalformedMs) < UART_MALFORMED_MS) {
        return;
    }
    lastMalformedMs = now;
    logEvent(LogLevel::Warn, "UART_MALFORMED", "bad line");
}

bool lineLinkWatched(State value) {
    return value == State::WaitReady || value == State::Running ||
           value == State::MarkerStop || value == State::ObstacleAvoid;
}

void onLinePacket(const LinePacket& pkt, uint32_t now) {
    lineState.any = true;
    lineState.seq++;
    lineState.lastMs = now;
    lineState.pkt = pkt;
    if (pkt.fault && lineMonitorArmed && lineLinkWatched(state)) {
        enterError("LINE_CAM_FAULT");
        return;
    }
    if (state == State::ObstacleAvoid) {
        avoidOnLine(pkt, now);
    }
}

void pollLineUart(uint32_t now) {
    for (int burst = 0; burst < UART_BURST_MAX; burst++) {
        if (!Serial2.available()) {
            break;
        }
        int raw = Serial2.read();
        if (raw < 0) {
            break;
        }
        if (raw == '\r') {
            continue;
        }
        if (raw == '\n') {
            if (uartOverflow) {
                warnMalformed(now);
            } else if (uartLen > 0) {
                uartBuf[uartLen] = '\0';
                LinePacket pkt;
                if (parseLinePacket(uartBuf, &pkt)) {
                    onLinePacket(pkt, now);
                } else {
                    warnMalformed(now);
                }
            }
            uartOverflow = false;
            uartLen = 0;
            continue;
        }
        if (uartOverflow) {
            continue;
        }
        if (uartLen >= (sizeof(uartBuf) - 1)) {
            uartOverflow = true;
            continue;
        }
        uartBuf[uartLen] = static_cast<char>(raw);
        uartLen++;
    }

    if (lineMonitorArmed && lineLinkWatched(state) && (now - lineState.lastMs) > UART_TIMEOUT_MS) {
        enterError("LINE_CAM_TIMEOUT");
    }
}

void updateWifi(uint32_t now) {
    if (state == State::SelfCheck || !wifiRadioReady) {
        return;
    }
    if (WiFi.status() == WL_CONNECTED) {
        if (!wifiUp) {
            wifiUp = true;
            wifiDownSince = 0;
            char ipText[16];
            formatIp(WiFi.localIP(), ipText, sizeof(ipText));
            logEvent(LogLevel::Info, "WIFI_RECONNECTED", "%s", ipText);
            applyRunningLed();
        }
        return;
    }

    if (wifiUp) {
        wifiUp = false;
        wifiDownSince = now;
        logEvent(LogLevel::Warn, "WIFI_DISCONNECTED", "link down");
        applyRunningLed();
    }
    if (wifiDownSince != 0 && (now - wifiDownSince) >= WIFI_LOST_LONG_MS && lineLinkWatched(state)) {
        enterError("WIFI_LOST_LONG");
    }
    if ((now - lastWifiBeginMs) >= WIFI_RECONNECT_MS) {
        lastWifiBeginMs = now;
        WiFi.reconnect();
    }
}

void updateHeartbeat(uint32_t now) {
    if (!wifiUp || (now - lastHeartbeatMs) < HEARTBEAT_MS) {
        return;
    }
    lastHeartbeatMs = now;
    const char* detail = "-";
    if (state == State::Error) {
        detail = errorCode;
    } else if (state == State::WaitReady) {
        detail = autoBlocked() ? autoBlockReason() : (waitHold ? "hold" : "auto");
    } else if (state == State::ObstacleAvoid) {
        detail = avoidStepName(avoid.step);
    } else if (state == State::Manual) {
        detail = remoteLinked(now) ? (remote.armed ? "armed" : "center_sticks") : "no_remote";
    } else if (state == State::MarkerStop && markerStopMs == MARKER_HOLD) {
        detail = "hold";
    }
    char line[96];
    snprintf(line, sizeof(line), "HB:%s:%u:%d:%d:%s\n", stateName(state), static_cast<unsigned>(markerLog.handled),
             markerLog.lastId, flashOn ? 1 : 0, detail);
    (void)udpSend(line);
}

void setup() {
    releaseSleepHolds();
    initArcPinSafe();
    initMotorPinsSafe();
    initIndicatorPinsSafe();
    pinMode(PIN_US_TRIG, OUTPUT);
    digitalWrite(PIN_US_TRIG, LOW);
    pinMode(PIN_US_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_US_ECHO), onEchoEdge, CHANGE);
    ledcAttach(PIN_MOTOR_L_EN, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
    ledcWrite(PIN_MOTOR_L_EN, 0);
    ledcAttach(PIN_MOTOR_R_EN, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
    ledcWrite(PIN_MOTOR_R_EN, 0);
    Serial.setTxBufferSize(SERIAL_TX_BUFFER_SIZE);
    Serial.begin(SERIAL_BAUD);
    if (USE_LINE_CAMERA) {
        Serial2.setTimeout(0);
        Serial2.begin(LINECAM_BAUD, SERIAL_8N1, PIN_LINECAM_RX, -1);
        Serial2.setTimeout(0);
    }
    logEvent(LogLevel::Info, "BOOT", "%s %s", FW_NAME, FW_VERSION);
    state = State::SelfCheck;
    selfGo(SelfStep::Serial, millis());
}

void loop() {
    uint32_t now = millis();
    pollUdp(now);
    pollSerialCommands(now);
    if (USE_LINE_CAMERA) {
        pollLineUart(now);
    }
    pollRemote(now);
    updateSonar(now);
    updateMission(now);
    updateArc(now);
    updateMotors(now);
    updateLed(now);
    updateBuzzer(now);
    updateWifi(now);
    updateHeartbeat(now);
    if (state == State::PowerOff && buzzerIsIdle()) {
        if (remote.started) {
            esp_now_deinit();
        }
        holdPinsLowForSleep();
        esp_deep_sleep_start();
    }
    yield();
}
