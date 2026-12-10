#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace remote_link {

const uint8_t MAGIC0 = 'S';
const uint8_t MAGIC1 = 'L';
const uint8_t VERSION = 2;

const uint8_t TYPE_CONTROL = 1;
const uint8_t TYPE_STATUS = 2;

const uint8_t CONTROL_SPEED_MASK = 0x03;
const uint8_t CONTROL_ARC = 0x04;
const uint8_t SPEED_LEVELS = 3;

const uint8_t STATUS_MANUAL = 0x01;
const uint8_t STATUS_AUTO_BLOCKED = 0x02;
const uint8_t STATUS_WIFI = 0x04;
const uint8_t STATUS_LAPTOP = 0x08;
const uint8_t STATUS_LINE = 0x10;
const uint8_t STATUS_OBSTACLE = 0x20;
const uint8_t STATUS_REMOTE = 0x40;
const uint8_t STATUS_ARMED = 0x80;

const uint8_t STATUS2_FLASH = 0x01;
const uint8_t STATUS2_ARC = 0x02;
const uint8_t STATUS2_ARC_LOCK = 0x04;
const uint8_t STATUS2_AVOID_LEFT = 0x08;

enum WireState : uint8_t {
    WS_SELF_CHECK = 0,
    WS_WAIT_READY = 1,
    WS_RUNNING = 2,
    WS_MARKER_STOP = 3,
    WS_OBSTACLE_AVOID = 4,
    WS_ERROR = 5,
    WS_POWEROFF = 6,
    WS_MANUAL = 7,
    WS_COUNT = 8
};

const size_t DETAIL_LEN = 16;
const uint16_t SONAR_NONE = 0xFFFF;

struct Control {
    uint8_t group;
    uint8_t seq;
    int8_t throttle;
    int8_t turn;
    uint8_t flags;
    uint8_t modeCount;
    uint8_t stopCount;
    uint8_t contCount;
    uint8_t flashCount;
    uint16_t battMv;
};

struct Status {
    uint8_t group;
    uint8_t state;
    uint8_t markers;
    int16_t lastMarker;
    uint8_t flags;
    uint8_t flags2;
    uint16_t sonarCm;
    int8_t leftPct;
    int8_t rightPct;
    char detail[DETAIL_LEN + 1];
};

const size_t HEADER_LEN = 5;
const size_t CONTROL_LEN = HEADER_LEN + 11;
const size_t STATUS_LEN = HEADER_LEN + 9 + DETAIL_LEN + 2;
const size_t MAX_LEN = STATUS_LEN;

inline void putHeader(uint8_t* b, uint8_t type, uint8_t group) {
    b[0] = MAGIC0;
    b[1] = MAGIC1;
    b[2] = VERSION;
    b[3] = type;
    b[4] = group;
}

inline bool checkHeader(const uint8_t* b, size_t len, uint8_t type, uint8_t group, size_t need) {
    return b != nullptr && len >= need && b[0] == MAGIC0 && b[1] == MAGIC1 && b[2] == VERSION &&
           b[3] == type && b[4] == group;
}

inline void put16(uint8_t* b, uint16_t v) {
    b[0] = static_cast<uint8_t>(v & 0xFF);
    b[1] = static_cast<uint8_t>(v >> 8);
}

inline uint16_t get16(const uint8_t* b) {
    return static_cast<uint16_t>(b[0] | (static_cast<uint16_t>(b[1]) << 8));
}

inline int8_t clampPercent(int8_t v) {
    if (v > 100) {
        return 100;
    }
    if (v < -100) {
        return -100;
    }
    return v;
}

inline uint8_t speedLevel(uint8_t flags) {
    uint8_t lvl = flags & CONTROL_SPEED_MASK;
    return lvl < SPEED_LEVELS ? lvl : static_cast<uint8_t>(SPEED_LEVELS - 1);
}

inline size_t encodeControl(const Control& c, uint8_t* out, size_t cap) {
    if (out == nullptr || cap < CONTROL_LEN) {
        return 0;
    }
    putHeader(out, TYPE_CONTROL, c.group);
    uint8_t* p = out + HEADER_LEN;
    p[0] = c.seq;
    p[1] = static_cast<uint8_t>(c.throttle);
    p[2] = static_cast<uint8_t>(c.turn);
    p[3] = c.flags;
    p[4] = c.modeCount;
    p[5] = c.stopCount;
    p[6] = c.contCount;
    p[7] = c.flashCount;
    put16(p + 8, c.battMv);
    p[10] = 0;
    return CONTROL_LEN;
}

inline bool decodeControl(const uint8_t* in, size_t len, uint8_t group, Control* c) {
    if (c == nullptr || !checkHeader(in, len, TYPE_CONTROL, group, CONTROL_LEN)) {
        return false;
    }
    const uint8_t* p = in + HEADER_LEN;
    c->group = group;
    c->seq = p[0];
    c->throttle = clampPercent(static_cast<int8_t>(p[1]));
    c->turn = clampPercent(static_cast<int8_t>(p[2]));
    c->flags = p[3];
    c->modeCount = p[4];
    c->stopCount = p[5];
    c->contCount = p[6];
    c->flashCount = p[7];
    c->battMv = get16(p + 8);
    return true;
}

inline size_t encodeStatus(const Status& s, uint8_t* out, size_t cap) {
    if (out == nullptr || cap < STATUS_LEN) {
        return 0;
    }
    putHeader(out, TYPE_STATUS, s.group);
    uint8_t* p = out + HEADER_LEN;
    p[0] = s.state;
    p[1] = s.markers;
    p[2] = 0;
    put16(p + 3, static_cast<uint16_t>(s.lastMarker));
    p[5] = s.flags;
    put16(p + 6, s.sonarCm);
    p[8] = s.flags2;
    memset(p + 9, 0, DETAIL_LEN);
    size_t n = strnlen(s.detail, DETAIL_LEN);
    memcpy(p + 9, s.detail, n);
    p[9 + DETAIL_LEN] = static_cast<uint8_t>(clampPercent(s.leftPct));
    p[10 + DETAIL_LEN] = static_cast<uint8_t>(clampPercent(s.rightPct));
    return STATUS_LEN;
}

inline bool decodeStatus(const uint8_t* in, size_t len, uint8_t group, Status* s) {
    if (s == nullptr || !checkHeader(in, len, TYPE_STATUS, group, STATUS_LEN)) {
        return false;
    }
    const uint8_t* p = in + HEADER_LEN;
    s->group = group;
    s->state = p[0] < static_cast<uint8_t>(WS_COUNT) ? p[0] : static_cast<uint8_t>(WS_ERROR);
    s->markers = p[1];
    s->lastMarker = static_cast<int16_t>(get16(p + 3));
    s->flags = p[5];
    s->sonarCm = get16(p + 6);
    s->flags2 = p[8];
    memcpy(s->detail, p + 9, DETAIL_LEN);
    s->detail[DETAIL_LEN] = '\0';
    for (size_t i = 0; i < DETAIL_LEN && s->detail[i] != '\0'; i++) {
        char ch = s->detail[i];
        if (ch < 32 || ch > 126) {
            s->detail[i] = '?';
        }
    }
    s->leftPct = clampPercent(static_cast<int8_t>(p[9 + DETAIL_LEN]));
    s->rightPct = clampPercent(static_cast<int8_t>(p[10 + DETAIL_LEN]));
    return true;
}

inline const char* wireStateName(uint8_t s) {
    switch (s) {
        case WS_SELF_CHECK:
            return "CHECK";
        case WS_WAIT_READY:
            return "READY";
        case WS_RUNNING:
            return "LINE";
        case WS_MARKER_STOP:
            return "MARKER";
        case WS_OBSTACLE_AVOID:
            return "AVOID";
        case WS_ERROR:
            return "ERROR";
        case WS_POWEROFF:
            return "OFF";
        case WS_MANUAL:
            return "MANUAL";
        default:
            return "?";
    }
}

struct PressTracker {
    bool primed = false;
    uint8_t mode = 0;
    uint8_t stop = 0;
    uint8_t cont = 0;
    uint8_t flash = 0;

    struct Edges {
        bool mode;
        bool stop;
        bool cont;
        bool flash;
    };

    Edges update(const Control& c) {
        Edges e{false, false, false, false};
        if (primed) {
            e.mode = c.modeCount != mode;
            e.stop = c.stopCount != stop;
            e.cont = c.contCount != cont;
            e.flash = c.flashCount != flash;
        }
        primed = true;
        mode = c.modeCount;
        stop = c.stopCount;
        cont = c.contCount;
        flash = c.flashCount;
        return e;
    }

    void forget() { primed = false; }
};

}
