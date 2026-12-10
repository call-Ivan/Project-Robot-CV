#pragma once

#include <stdint.h>
#include <stddef.h>
#include "marker_rules.h"

const char FW_NAME[] = "SLEDynamics";
const char FW_VERSION[] = "3.1.0";

const uint32_t SERIAL_BAUD = 115200;
const uint16_t SERIAL_TX_BUFFER_SIZE = 512;

const uint8_t PIN_MOTOR_L_EN = 33;
const uint8_t PIN_MOTOR_L_IN1 = 25;
const uint8_t PIN_MOTOR_L_IN2 = 26;
const uint8_t PIN_MOTOR_R_EN = 13;
const uint8_t PIN_MOTOR_R_IN3 = 27;
const uint8_t PIN_MOTOR_R_IN4 = 14;

const uint8_t PIN_BUZZER = 4;
const uint8_t PIN_LED_GREEN = 18;
const uint8_t PIN_LED_RED = 19;
const uint8_t PIN_US_TRIG = 23;
const uint8_t PIN_US_ECHO = 21;
const uint8_t PIN_LINECAM_RX = 16;
const bool USE_LINE_CAMERA = false;

const uint8_t PIN_ARC_RELAY = 32;
const bool ARC_ACTIVE_HIGH = false;
const bool ARC_OPEN_DRAIN = true;
const uint32_t ARC_MAX_ON_MS = 4000;
const uint32_t ARC_COOLDOWN_MS = 500;

const uint16_t SONAR_MAX_CM = 100;
const uint16_t SONAR_INTERVAL_MS = 50;
const uint8_t SONAR_CONFIRM = 2;
const uint16_t SONAR_TRIG_US = 10;

const bool MOTOR_SWAP = false;
const bool MOTOR_LEFT_INVERT = true;
const bool MOTOR_RIGHT_INVERT = true;

const float KP = 0.8f;
const float KI = 0.0f;
const float KD = 0.05f;
const float I_CLAMP = 100.0f;
const float LINE_LOOKAHEAD = 0.3f;
const int16_t MAX_DIFF = 90;
const int16_t BASE_SPEED = 115;
const int16_t TURN_SPEED = 80;
const float TURN_SLOW_ERR = 40.0f;
const int16_t MOTOR_MIN_PWM = 60;
const int16_t MOTOR_STOP_PWM = 15;
const int16_t MAX_PWM = 255;
const int16_t AUTO_MAX_PWM = 140;
const uint16_t RAMP_MS = 50;
const uint16_t MOTOR_TICK_MS = 20;
const uint32_t MOTOR_PWM_HZ = 1000;
const uint8_t MOTOR_PWM_BITS = 8;

const bool PID_INVERT = false;
const bool LINE_CAM_INVERT = false;
const float PID_DT = 1.0f / 30.0f;
const uint16_t PID_DT_MAX_MS = 150;

const uint16_t OBSTACLE_CM = 20;
const uint16_t OBSTACLE_CLEAR_CM = 35;
const uint32_t OBSTACLE_STUCK_MS = 8000;

const int16_t AVOID_PWM = 100;
const uint16_t AVOID_STOP_MS = 150;
const uint16_t AVOID_BACK_MS = 300;
const uint16_t AVOID_TURN_OUT_MS = 300;
const bool AVOID_FIRST_RIGHT = true;
const uint16_t AVOID_LOOK_MS = 300;
const uint16_t AVOID_LOOK_SETTLE_MS = 100;
const uint16_t AVOID_SIDE_MARGIN_CM = 10;
const int16_t AVOID_ARC_INNER_PWM = 70;
const int16_t AVOID_ARC_OUTER_PWM = 120;
const uint32_t AVOID_ARC_MIN_MS = 800;
const uint32_t AVOID_ARC_MAX_MS = 5000;
const int16_t AVOID_ALIGN_PWM = 80;
const int16_t AVOID_ALIGN_TOL_PX = 10;
const int16_t AVOID_ALIGN_CENTER_PX = 30;
const uint32_t AVOID_ALIGN_MAX_MS = 1500;
const uint8_t AVOID_MAX_RETRIES = 2;
const uint32_t AVOID_REPEAT_MS = 4000;
const uint8_t AVOID_MAX_EPISODES = 3;

const uint16_t LINE_LOST_GRACE_MS = 400;
const uint16_t LINE_LOST_WAIT_MS = 3000;
const uint16_t UART_TIMEOUT_MS = 500;
const uint16_t UART_MALFORMED_MS = 1000;
const uint32_t LINECAM_BAUD = 115200;
const int UART_BURST_MAX = 64;

const uint16_t UDP_LOCAL_PORT = 4211;
const uint16_t UDP_REMOTE_PORT = 4210;

const uint32_t WIFI_CONNECT_TIMEOUT_MS = 10000;
const uint32_t WIFI_RECONNECT_MS = 5000;
const uint32_t WIFI_LOST_LONG_MS = 30000;

const uint8_t HELLO_TRIES = 10;
const uint32_t HELLO_INTERVAL_MS = 1000;
const uint32_t HEARTBEAT_MS = 1000;
const uint32_t LAPTOP_STALE_MS = 10000;

const uint8_t REMOTE_GROUP = 0x5A;
const uint8_t ESPNOW_CHANNEL = 1;
const uint32_t REMOTE_STATUS_MS = 200;
const uint32_t REMOTE_LINK_MS = 300;
const int16_t MANUAL_SPEED[3] = {120, 180, 255};
const int16_t MANUAL_TURN[3] = {110, 150, 180};
const int8_t MANUAL_ARM_PCT = 10;
const bool MANUAL_SONAR_LIMIT = false;
const uint16_t MANUAL_SLOW_CM = 60;

const bool ASSIST_AT_BOOT = false;
const float ROBOT_WIDTH_CM = 31.0f;
const float ROBOT_LENGTH_CM = 34.5f;
const float ASSIST_OBST_WIDTH_CM = 15.0f;
const float ASSIST_OBST_DEPTH_CM = 15.0f;
const float ASSIST_MARGIN_CM = 8.0f;
const int16_t ASSIST_DRIVE_PWM = 255;
const int16_t ASSIST_TURN_PWM = 255;
const float ASSIST_SPEED_CM_S = 65.0f;
const float ASSIST_TURN_DEG_S = 110.0f;
const bool ASSIST_FIRST_RIGHT = false;
const uint16_t ASSIST_SETTLE_MS = 250;
const uint16_t ASSIST_MEASURE_MS = 400;
const uint32_t ASSIST_TRIGGER_MS = 1500;
const uint16_t ASSIST_START_CM = 25;
const uint8_t ASSIST_CREEP_PCT = 45;
const uint8_t ASSIST_START_READS = 2;
const uint8_t MANUAL_CREEP_PCT = 40;
const uint16_t MANUAL_ACCEL_PER_S = 900;
const uint16_t MANUAL_DECEL_PER_S = 2500;

const uint8_t SELF_SONAR_PINGS = 5;
const uint32_t SELF_LINE_WAIT_MS = 5000;

const uint32_t WAIT_READY_MS = 5000;

const size_t LOG_RING_LEN = 20;
const size_t LOG_LINE_LEN = 120;

#define LOG_LEVEL_DEBUG 0
#define LOG_LEVEL_INFO 1
#define LOG_LEVEL_WARN 2
#define LOG_LEVEL_ERROR 3
#define DEBUG_LEVEL LOG_LEVEL_INFO

const size_t LOG_BUFFER_SIZE = 160;

const uint16_t LED_UPDATE_MS = 10;
const uint16_t LED_FAST_ON_MS = 200;
const uint16_t LED_FAST_OFF_MS = 200;
const uint16_t LED_OBSTACLE_ON_MS = 100;
const uint16_t LED_OBSTACLE_OFF_MS = 100;
const uint16_t LED_WARN_ON_MS = 500;
const uint16_t LED_WARN_OFF_MS = 500;
const uint16_t LED_MISSION_ON_MS = 500;
const uint16_t LED_MISSION_OFF_MS = 500;
const uint16_t LED_MANUAL_MS = 300;
const uint16_t LED_BLOCKED_MS = 500;
const uint8_t LED_MARKER_BLINK_COUNT = 3;

const uint16_t BUZZER_UPDATE_MS = 10;

const uint16_t BUZZ_START_FREQ = 2700;
const uint16_t BUZZ_START_ON_MS = 100;
const uint16_t BUZZ_START_OFF_MS = 100;
const uint8_t BUZZ_START_REPS = 2;

const uint16_t BUZZ_MARKER_FREQ = 3000;
const uint16_t BUZZ_MARKER_ON_MS = 100;
const uint16_t BUZZ_MARKER_OFF_MS = 0;
const uint8_t BUZZ_MARKER_REPS = 1;

const uint16_t BUZZ_WARNING_FREQ = 2500;
const uint16_t BUZZ_WARNING_ON_MS = 200;
const uint16_t BUZZ_WARNING_OFF_MS = 200;
const uint8_t BUZZ_WARNING_REPS = 2;

const uint16_t BUZZ_ERROR_FREQ = 2000;
const uint16_t BUZZ_ERROR_ON_MS = 500;
const uint16_t BUZZ_ERROR_OFF_MS = 2000;
const uint8_t BUZZ_ERROR_REPS = 3;

const uint16_t BUZZ_MISSION_FREQ = 3000;
const uint16_t BUZZ_MISSION_ON_MS = 500;
const uint16_t BUZZ_MISSION_OFF_MS = 0;
const uint8_t BUZZ_MISSION_REPS = 1;

const uint16_t BUZZ_POWEROFF_FREQ = 2000;
const uint16_t BUZZ_POWEROFF_ON_MS = 500;
const uint16_t BUZZ_POWEROFF_OFF_MS = 0;
const uint8_t BUZZ_POWEROFF_REPS = 1;

const uint16_t BUZZ_SELF_FREQ = 2700;
const uint16_t BUZZ_SELF_ON_MS = 100;
const uint16_t BUZZ_SELF_OFF_MS = 0;
const uint8_t BUZZ_SELF_REPS = 1;

const MarkerRule MARKER_RULES[] = {
    {1, 3000, FlashAct::On},
};
const int NUM_MARKER_RULES = sizeof(MARKER_RULES) / sizeof(MARKER_RULES[0]);
const uint32_t MARKER_REPEAT_MS = 10000;
