#pragma once

#include <math.h>

struct AssistGeom {
    float robotWidthCm;
    float robotLengthCm;
    float obstWidthCm;
    float obstDepthCm;
    float marginCm;
    float gapCm;
};

struct AssistPlan {
    float sweepCm;
    float backCm;
    float sideCm;
    float passCm;
    float sideFreeCm;
};

inline AssistPlan planAssist(const AssistGeom& g) {
    AssistPlan p;
    float halfL = g.robotLengthCm * 0.5f;
    float halfW = g.robotWidthCm * 0.5f;
    p.sweepCm = sqrtf(halfL * halfL + halfW * halfW);
    float need = p.sweepCm + g.marginCm - (g.gapCm + halfL);
    p.backCm = need > 0.0f ? need : 0.0f;
    float gap = g.gapCm + p.backCm;
    p.sideCm = g.obstWidthCm * 0.5f + halfW + g.marginCm;
    p.passCm = gap + g.obstDepthCm + g.robotLengthCm + g.marginCm;
    p.sideFreeCm = p.sideCm + g.marginCm;
    return p;
}

inline unsigned long legMs(float amount, float perSecond) {
    if (perSecond <= 0.0f || amount <= 0.0f) {
        return 0;
    }
    return static_cast<unsigned long>(amount / perSecond * 1000.0f + 0.5f);
}
