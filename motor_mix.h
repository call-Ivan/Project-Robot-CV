#pragma once

#include <stdint.h>

struct MotorShape {
    int16_t maxPwm;
    int16_t minPwm;
    int16_t stopPwm;
};

inline int32_t clampAbs(int32_t v, int32_t limit) {
    if (v > limit) {
        return limit;
    }
    if (v < -limit) {
        return -limit;
    }
    return v;
}

inline int16_t shapePwm(int32_t effort, const MotorShape& s) {
    int32_t mag = effort < 0 ? -effort : effort;
    if (mag < s.stopPwm || mag == 0) {
        return 0;
    }
    if (mag > s.maxPwm) {
        mag = s.maxPwm;
    }
    int32_t span = s.maxPwm - s.stopPwm;
    int32_t out = s.maxPwm;
    if (span > 0) {
        out = s.minPwm + ((mag - s.stopPwm) * (s.maxPwm - s.minPwm) + span / 2) / span;
    }
    if (out > s.maxPwm) {
        out = s.maxPwm;
    }
    return static_cast<int16_t>(effort < 0 ? -out : out);
}

inline void mixDifferential(int32_t base, int32_t diff, const MotorShape& s,
                            int16_t* left, int16_t* right) {
    diff = clampAbs(diff, s.maxPwm);
    int32_t l = base + diff;
    int32_t r = base - diff;
    int32_t hi = l > r ? l : r;
    int32_t lo = l < r ? l : r;
    if (hi > s.maxPwm) {
        int32_t shift = hi - s.maxPwm;
        l -= shift;
        r -= shift;
    } else if (lo < -s.maxPwm) {
        int32_t shift = -s.maxPwm - lo;
        l += shift;
        r += shift;
    }
    *left = shapePwm(l, s);
    *right = shapePwm(r, s);
}

inline int32_t forwardLimitPct(bool hasEcho, int32_t cm, int32_t stopCm, int32_t slowCm, int32_t floorPct) {
    floorPct = floorPct < 0 ? 0 : (floorPct > 100 ? 100 : floorPct);
    if (!hasEcho) {
        return 100;
    }
    if (cm <= stopCm) {
        return floorPct;
    }
    if (cm >= slowCm) {
        return 100;
    }
    return floorPct + ((100 - floorPct) * (cm - stopCm)) / (slowCm - stopCm);
}

inline void manualMix(int32_t throttle, int32_t turn, int32_t speed, int32_t turnSpeed,
                      int32_t forwardPct, const MotorShape& s, int16_t* left, int16_t* right) {
    throttle = clampAbs(throttle, 100);
    turn = clampAbs(turn, 100);
    forwardPct = forwardPct < 0 ? 0 : (forwardPct > 100 ? 100 : forwardPct);
    if (throttle > 0) {
        throttle = throttle * forwardPct / 100;
    }
    int32_t t = throttle * speed / 100;
    int32_t r = turn * turnSpeed / 100;
    int32_t l = t + r;
    int32_t rr = t - r;
    int32_t limit = speed > turnSpeed ? speed : turnSpeed;
    if (limit > s.maxPwm) {
        limit = s.maxPwm;
    }
    int32_t big = l < 0 ? -l : l;
    int32_t big2 = rr < 0 ? -rr : rr;
    if (big2 > big) {
        big = big2;
    }
    if (big > limit && big > 0) {
        l = l * limit / big;
        rr = rr * limit / big;
    }
    *left = shapePwm(l, s);
    *right = shapePwm(rr, s);
}
