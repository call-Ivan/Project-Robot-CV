#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

struct LinePacket {
    bool lost;
    bool fault;
    bool nearOk;
    bool farOk;
    int16_t nearErr;
    int16_t farErr;
};

namespace line_protocol_detail {

inline const char* skipSpaces(const char* p) {
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    return p;
}

inline const char* readField(const char* p, bool* ok, int16_t* value) {
    if (*p == '-' && (p[1] == '\0' || p[1] == ' ' || p[1] == '\t')) {
        *ok = false;
        *value = 0;
        return p + 1;
    }
    char* end = nullptr;
    long v = strtol(p, &end, 10);
    if (end == p || end == nullptr) {
        return nullptr;
    }
    if (*end != '\0' && *end != ' ' && *end != '\t') {
        return nullptr;
    }
    if (v < -1000 || v > 1000) {
        return nullptr;
    }
    *ok = true;
    *value = static_cast<int16_t>(v);
    return end;
}

}

inline bool parseLinePacket(const char* text, LinePacket* out) {
    using namespace line_protocol_detail;
    if (text == nullptr || out == nullptr) {
        return false;
    }
    const char* p = skipSpaces(text);
    if (strcmp(p, "LOST") == 0) {
        *out = LinePacket{true, false, false, false, 0, 0};
        return true;
    }
    if (strcmp(p, "NOCAM") == 0) {
        *out = LinePacket{true, true, false, false, 0, 0};
        return true;
    }
    LinePacket pkt{false, false, false, false, 0, 0};
    p = readField(p, &pkt.nearOk, &pkt.nearErr);
    if (p == nullptr) {
        return false;
    }
    p = skipSpaces(p);
    if (*p != '\0') {
        p = readField(p, &pkt.farOk, &pkt.farErr);
        if (p == nullptr) {
            return false;
        }
        p = skipSpaces(p);
        if (*p != '\0') {
            return false;
        }
    }
    pkt.lost = !pkt.nearOk && !pkt.farOk;
    *out = pkt;
    return true;
}

inline bool lineAlongRobot(const LinePacket& p, int16_t skewTol, int16_t centerTol) {
    if (p.lost || !p.nearOk || !p.farOk) {
        return false;
    }
    int skew = p.farErr - p.nearErr;
    if (skew < 0) {
        skew = -skew;
    }
    int center = p.nearErr < 0 ? -p.nearErr : p.nearErr;
    return skew <= skewTol && center <= centerTol;
}
