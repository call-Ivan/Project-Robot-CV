#include <WiFi.h>
#include <WiFiUdp.h>
#include "config.h"
#include "demo_types.h"

#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""
#endif
#ifndef WIFI_PASS
#define WIFI_PASS ""
#endif
#ifndef LAPTOP_IP
#define LAPTOP_IP ""
#endif

static void motorRaw(uint8_t en, uint8_t inA, uint8_t inB, int speed) {
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  if (speed > 0) {
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else if (speed < 0) {
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  } else {
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
  ledcWrite(en, abs(speed));
}

static void motors(int left, int right) {
  if (MOTOR_LEFT_INVERT) left = -left;
  if (MOTOR_RIGHT_INVERT) right = -right;
  if (MOTOR_SWAP) {
    int t = left;
    left = right;
    right = t;
  }
  motorRaw(PIN_MOTOR_L_EN, PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, left);
  motorRaw(PIN_MOTOR_R_EN, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4, right);
}

static void motorsStop() { motors(0, 0); }

struct Beeper {
  uint8_t left = 0;
  uint16_t freq = 2000;
  uint16_t onMs = 100, offMs = 100;
  bool on = false;
  uint32_t t = 0;
} beeper;

static void beep(uint8_t count, uint16_t freq = 2000, uint16_t onMs = 100, uint16_t offMs = 100) {
  beeper.left = count;
  beeper.freq = freq;
  beeper.onMs = onMs;
  beeper.offMs = offMs;
  beeper.on = false;
  beeper.t = 0;
  noTone(PIN_BUZZER);
}

static void updateBeeper(uint32_t now) {
  if (beeper.on) {
    if (now - beeper.t >= beeper.onMs) {
      noTone(PIN_BUZZER);
      beeper.on = false;
      beeper.t = now;
    }
  } else if (beeper.left > 0 && (beeper.t == 0 || now - beeper.t >= beeper.offMs)) {
    tone(PIN_BUZZER, beeper.freq);
    beeper.on = true;
    beeper.left--;
    beeper.t = now;
  }
}

static void setLed(uint8_t pin, Led mode, uint32_t now) {
  bool on = false;
  switch (mode) {
    case Led::Off: on = false; break;
    case Led::On: on = true; break;
    case Led::SlowBlink: on = (now / 500) % 2; break;
    case Led::FastBlink: on = (now / 120) % 2; break;
  }
  digitalWrite(pin, on ? HIGH : LOW);
}

static uint16_t sonarCm = 0;
static uint8_t closeCount = 0;
static uint32_t sonarT = 0;
static bool sonarSeen = false;

static uint16_t sonarRead() {
  digitalWrite(PIN_US_TRIG, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_US_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  unsigned long us = pulseIn(PIN_US_ECHO, HIGH, (unsigned long)SONAR_MAX_CM * 58UL + 500UL);
  if (us == 0) return 0;
  return (uint16_t)(us / 58UL);
}

static void updateSonar(uint32_t now) {
  if (now - sonarT < SONAR_INTERVAL_MS) return;
  sonarT = now;
  sonarCm = sonarRead();
  if (sonarCm > 0) sonarSeen = true;
  bool close = sonarCm > 0 && sonarCm < OBSTACLE_CM;
  closeCount = close ? (uint8_t)min(closeCount + 1, 250) : 0;
}

static bool obstacle() { return closeCount >= SONAR_CONFIRM; }

static WiFiUDP udp;
static bool wifiTried = false;
static bool wifiUp = false;
static uint32_t wifiStartMs = 0;
static IPAddress laptop;
static bool laptopKnown = false;
static uint32_t hbT = 0;

static void sendLine(const char* text) {
  Serial.println(text);
  if (!wifiUp) return;
  IPAddress dest = laptopKnown ? laptop : IPAddress(255, 255, 255, 255);
  udp.beginPacket(dest, UDP_LAPTOP_PORT);
  udp.print(text);
  udp.print('\n');
  udp.endPacket();
}

static void startWifi() {
  if (strlen(WIFI_SSID) == 0) {
    Serial.println("Wi-Fi: no WIFI_SSID in secrets.h, demo without the laptop");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  wifiTried = true;
  wifiStartMs = millis();
  Serial.printf("Wi-Fi: connecting to %s\n", WIFI_SSID);
  if (strlen(LAPTOP_IP) > 0 && laptop.fromString(LAPTOP_IP)) laptopKnown = true;
}

static void updateWifi(uint32_t now) {
  if (!wifiTried) return;
  bool up = WiFi.status() == WL_CONNECTED;
  if (up && !wifiUp) {
    wifiUp = true;
    udp.begin(UDP_LISTEN_PORT);
    Serial.printf("Wi-Fi: up, IP %s\n", WiFi.localIP().toString().c_str());
    sendLine("HELLO");
    beep(1, 3000, 60);
  } else if (!up && wifiUp) {
    wifiUp = false;
    Serial.println("Wi-Fi: lost");
  } else if (!up && now - wifiStartMs > WIFI_TIMEOUT_MS && wifiStartMs != 0) {
    Serial.println("Wi-Fi: no network, demo goes on without the laptop (retrying in the background)");
    wifiStartMs = 0;
  }
}

static const char* stName(St s) {
  switch (s) {
    case St::Wait: return "WAIT_READY";
    case St::Drive: return "RUNNING";
    case St::AvoidStop:
    case St::AvoidBack:
    case St::AvoidTurn: return "OBSTACLE_AVOID";
    case St::Marker: return "MARKER_STOP";
    case St::Stopped: return "STOPPED";
    case St::Test: return "MOTOR_TEST";
  }
  return "?";
}

static St st = St::Wait;
static uint32_t stT = 0;
static uint8_t turns = 0;
static uint8_t testStep = 0;
static int lastMarker = -1;
static uint32_t lastMarkerMs = 0;
static int currentMarker = -1;
static bool held = false;

static void go(St s) {
  st = s;
  stT = millis();
  char buf[64];
  snprintf(buf, sizeof(buf), "LOG:INFO:STATE:%s", stName(s));
  sendLine(buf);
}

static void onMarker(int id) {
  char buf[48];
  uint32_t now = millis();
  if (st == St::Marker && id == currentMarker) {
    snprintf(buf, sizeof(buf), "ACK:%d", id);
    sendLine(buf);
    return;
  }
  if (id == lastMarker && now - lastMarkerMs < MARKER_REPEAT_MS) {
    snprintf(buf, sizeof(buf), "SKIP:%d:REPEAT", id);
    sendLine(buf);
    return;
  }
  if (st != St::Drive) {
    snprintf(buf, sizeof(buf), "SKIP:%d:NOT_DRIVING", id);
    sendLine(buf);
    return;
  }
  motorsStop();
  currentMarker = id;
  lastMarker = id;
  lastMarkerMs = now;
  snprintf(buf, sizeof(buf), "ACK:%d", id);
  sendLine(buf);
  beep(2, 2500, 120, 120);
  go(St::Marker);
}

static void handleCommand(String cmd) {
  cmd.trim();
  String low = cmd;
  low.toLowerCase();
  if (low.length() == 0) return;
  if (low == "continue" || low == "c") {
    held = false;
    if (st == St::Wait || st == St::Stopped || st == St::Marker) {
      beep(2, 2000, 80, 80);
      go(St::Drive);
    }
  } else if (low == "stop" || low == "s") {
    motorsStop();
    held = true;
    beep(1, 1000, 300);
    go(St::Stopped);
  } else if (low == "test") {
    motorsStop();
    testStep = 0;
    go(St::Test);
  } else if (low.startsWith("marker:") || low.startsWith("marker ")) {
    onMarker(cmd.substring(7).toInt());
  } else if (low == "ping" || low == "hello_ack") {
  } else {
    Serial.printf("unknown command: %s (continue, stop, test, marker <id>)\n", cmd.c_str());
  }
}

static void pollCommands() {
  static String line;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line.length()) handleCommand(line);
      line = "";
    } else if (line.length() < 60) {
      line += ch;
    }
  }
  if (!wifiUp) return;
  int n = udp.parsePacket();
  while (n > 0) {
    char buf[96];
    int len = udp.read(buf, sizeof(buf) - 1);
    if (len > 0) {
      laptop = udp.remoteIP();
      laptopKnown = true;
      buf[len] = 0;
      char* save = nullptr;
      for (char* tok = strtok_r(buf, "\r\n", &save); tok; tok = strtok_r(nullptr, "\r\n", &save))
        handleCommand(String(tok));
    }
    n = udp.parsePacket();
  }
}

static void updateDemo(uint32_t now) {
  uint32_t dt = now - stT;
  switch (st) {
    case St::Wait:
      motorsStop();
      if (!held && dt >= START_DELAY_MS) {
        beep(2, 2000, 80, 80);
        go(St::Drive);
      }
      break;

    case St::Drive:
      if (obstacle()) {
        motorsStop();
        turns = 0;
        beep(1, 1200, 200);
        char buf[48];
        snprintf(buf, sizeof(buf), "LOG:INFO:OBSTACLE:%u cm", sonarCm);
        sendLine(buf);
        go(St::AvoidStop);
      } else {
        motors(DRIVE_PWM, DRIVE_PWM);
      }
      break;

    case St::AvoidStop:
      motorsStop();
      if (dt >= AVOID_STOP_MS) go(St::AvoidBack);
      break;

    case St::AvoidBack:
      motors(-BACK_PWM, -BACK_PWM);
      if (dt >= AVOID_BACK_MS) {
        motorsStop();
        go(St::AvoidTurn);
      }
      break;

    case St::AvoidTurn:
      motors(TURN_PWM, -TURN_PWM);
      if (dt >= AVOID_TURN_MS) {
        motorsStop();
        turns++;
        if (!obstacle()) {
          go(St::Drive);
        } else if (turns >= AVOID_MAX_TURNS) {
          sendLine("LOG:WARN:OBSTACLE_STUCK:send continue");
          beep(3, 800, 400, 300);
          held = true;
          go(St::Stopped);
        } else {
          go(St::AvoidTurn);
        }
      }
      break;

    case St::Marker:
      motorsStop();
      if (dt >= MARKER_STOP_MS) go(St::Drive);
      break;

    case St::Stopped:
      motorsStop();
      break;

    case St::Test: {
      static const int8_t steps[][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {-1, -1}};
      const uint8_t nSteps = sizeof(steps) / sizeof(steps[0]);
      uint8_t k = dt / (TEST_STEP_MS + 200);
      if (k >= nSteps) {
        motorsStop();
        sendLine("LOG:INFO:TEST:done");
        go(St::Stopped);
        break;
      }
      if (k != testStep || dt < 5) {
        testStep = k;
        static const char* names[] = {"left forward", "left back", "right forward", "right back",
                                      "both forward", "both back"};
        char buf[48];
        snprintf(buf, sizeof(buf), "LOG:INFO:TEST:%s", names[k]);
        sendLine(buf);
      }
      bool run = (dt % (TEST_STEP_MS + 200)) < TEST_STEP_MS;
      motors(run ? steps[k][0] * DRIVE_PWM : 0, run ? steps[k][1] * DRIVE_PWM : 0);
      break;
    }
  }

  Led g = Led::Off, r = Led::Off;
  switch (st) {
    case St::Wait: g = Led::SlowBlink; r = held ? Led::SlowBlink : Led::Off; break;
    case St::Drive: g = Led::On; break;
    case St::AvoidStop:
    case St::AvoidBack:
    case St::AvoidTurn: r = Led::On; break;
    case St::Marker: g = Led::FastBlink; break;
    case St::Stopped: r = Led::SlowBlink; break;
    case St::Test: g = Led::FastBlink; r = Led::FastBlink; break;
  }
  setLed(PIN_LED_GREEN, g, now);
  setLed(PIN_LED_RED, r, now);
}

static void heartbeat(uint32_t now) {
  if (now - hbT < HB_MS) return;
  hbT = now;
  char buf[96];
  snprintf(buf, sizeof(buf), "HB:%s:0:0:-:sonar %u cm", stName(st), sonarCm);
  if (wifiUp) {
    IPAddress dest = laptopKnown ? laptop : IPAddress(255, 255, 255, 255);
    udp.beginPacket(dest, UDP_LAPTOP_PORT);
    udp.print(buf);
    udp.print('\n');
    udp.endPacket();
  }
  Serial.println(buf);
}

static void selfTest() {
  Serial.println("Self-test: LEDs, buzzer, sonar");
  digitalWrite(PIN_LED_GREEN, HIGH);
  digitalWrite(PIN_LED_RED, HIGH);
  tone(PIN_BUZZER, 2000);
  delay(150);
  noTone(PIN_BUZZER);
  delay(350);
  digitalWrite(PIN_LED_GREEN, LOW);
  digitalWrite(PIN_LED_RED, LOW);
  uint16_t got = 0;
  for (int i = 0; i < 5; i++) {
    uint16_t cm = sonarRead();
    if (cm > 0) got = cm;
    delay(40);
  }
  if (got > 0) {
    Serial.printf("Sonar: OK, %u cm\n", got);
  } else {
    Serial.println("Sonar: no echo (nothing within 1.5 m, or check wiring)");
  }
}

void setup() {
  const uint8_t outs[] = {PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_R_IN3, PIN_MOTOR_R_IN4,
                          PIN_LED_GREEN, PIN_LED_RED, PIN_US_TRIG};
  for (uint8_t p : outs) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
  ledcAttach(PIN_MOTOR_L_EN, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
  ledcAttach(PIN_MOTOR_R_EN, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
  motorsStop();
  pinMode(PIN_US_ECHO, INPUT);

  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("=== SLEDynamics DEMO (no line camera, no remote) ===");
  Serial.println("Commands: continue, stop, test, marker <id>");
  Serial.printf("build %s %s | MOTOR_LEFT_INVERT=%d MOTOR_RIGHT_INVERT=%d MOTOR_SWAP=%d\n", __DATE__, __TIME__,
                MOTOR_LEFT_INVERT ? 1 : 0, MOTOR_RIGHT_INVERT ? 1 : 0, MOTOR_SWAP ? 1 : 0);
  selfTest();
  startWifi();
  Serial.printf("Start in %lu s. Send 'stop' to hold.\n", (unsigned long)(START_DELAY_MS / 1000));
  go(St::Wait);
}

void loop() {
  uint32_t now = millis();
  pollCommands();
  updateWifi(now);
  updateSonar(now);
  updateDemo(now);
  updateBeeper(now);
  heartbeat(now);
}
