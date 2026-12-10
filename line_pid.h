#pragma once

#include <math.h>
#include <stdint.h>

#include "line_protocol.h"

struct PidConfig {
    float kp;
    float ki;
    float kd;
    float iClamp;
    float maxDiff;
    float dt;
    bool invert;
};

const uint8_t BAND_NEAR = 1;
const uint8_t BAND_FAR = 2;

struct LineSteer {
    float e;
    uint8_t bands;
};

inline bool lineSteerError(const LinePacket& p, float lookahead, bool camInvert, LineSteer* out) {
    if (p.lost || (!p.nearOk && !p.farOk)) {
        return false;
    }
    float nearE = static_cast<float>(p.nearErr);
    float farE = static_cast<float>(p.farErr);
    if (camInvert) {
        nearE = -nearE;
        farE = -farE;
    }
    if (p.nearOk && p.farOk) {
        out->e = nearE + lookahead * (farE - nearE);
        out->bands = BAND_NEAR | BAND_FAR;
    } else if (p.nearOk) {
        out->e = nearE;
        out->bands = BAND_NEAR;
    } else {
        out->e = farE;
        out->bands = BAND_FAR;
    }
    return true;
}

struct LinePid {
    float integral = 0.0f;
    float ePrev = 0.0f;
    bool fresh = true;
    uint8_t bands = 0;

    void reset() {
        integral = 0.0f;
        ePrev = 0.0f;
        fresh = true;
        bands = 0;
    }

    float update(const PidConfig& c, const LineSteer& s) {
        if (fresh) {
            integral = 0.0f;
            ePrev = s.e;
            fresh = false;
        } else if (s.bands != bands) {
            ePrev = s.e;
        }
        bands = s.bands;
        integral += s.e * c.dt;
        if (integral > c.iClamp) {
            integral = c.iClamp;
        } else if (integral < -c.iClamp) {
            integral = -c.iClamp;
        }
        float u = c.kp * s.e + c.ki * integral + c.kd * (s.e - ePrev) / c.dt;
        ePrev = s.e;
        if (c.invert) {
            u = -u;
        }
        if (u > c.maxDiff) {
            u = c.maxDiff;
        } else if (u < -c.maxDiff) {
            u = -c.maxDiff;
        }
        return u;
    }
};

inline int32_t baseSpeedFor(float e, int32_t fast, int32_t slow, float fullErr) {
    float a = fabsf(e);
    if (fullErr <= 0.0f || a >= fullErr) {
        return slow;
    }
    float k = a / fullErr;
    return static_cast<int32_t>(lroundf(static_cast<float>(fast) - static_cast<float>(fast - slow) * k));
}
