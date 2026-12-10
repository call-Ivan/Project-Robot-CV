#pragma once

#include <stdint.h>

enum class FlashAct : uint8_t {
    Keep,
    On,
    Off,
    Toggle
};

const uint32_t MARKER_HOLD = 0xFFFFFFFFu;

struct MarkerRule {
    int id;
    uint32_t stopMs;
    FlashAct flash;
};

enum class MarkerVerdict : uint8_t {
    Act,
    Repeat,
    Unknown
};

inline const char* markerVerdictName(MarkerVerdict v) {
    switch (v) {
        case MarkerVerdict::Act:
            return "ACT";
        case MarkerVerdict::Repeat:
            return "REPEAT";
        case MarkerVerdict::Unknown:
            return "UNKNOWN";
    }
    return "UNKNOWN";
}

inline const MarkerRule* findMarkerRule(const MarkerRule* rules, int count, int id) {
    if (rules == nullptr) {
        return nullptr;
    }
    for (int i = 0; i < count; i++) {
        if (rules[i].id == id) {
            return &rules[i];
        }
    }
    return nullptr;
}

inline bool flashAfter(FlashAct act, bool current) {
    switch (act) {
        case FlashAct::On:
            return true;
        case FlashAct::Off:
            return false;
        case FlashAct::Toggle:
            return !current;
        case FlashAct::Keep:
            break;
    }
    return current;
}

inline bool markerRulesValid(const MarkerRule* rules, int count) {
    if (rules == nullptr || count < 0) {
        return false;
    }
    for (int i = 0; i < count; i++) {
        if (rules[i].id < 0) {
            return false;
        }
        for (int j = i + 1; j < count; j++) {
            if (rules[i].id == rules[j].id) {
                return false;
            }
        }
    }
    return true;
}

struct MarkerLog {
    int lastId = -1;
    uint32_t lastMs = 0;
    uint16_t handled = 0;

    MarkerVerdict classify(const MarkerRule* rules, int count, int id, uint32_t now,
                           uint32_t repeatMs) const {
        if (findMarkerRule(rules, count, id) == nullptr) {
            return MarkerVerdict::Unknown;
        }
        if (id == lastId && (now - lastMs) < repeatMs) {
            return MarkerVerdict::Repeat;
        }
        return MarkerVerdict::Act;
    }

    void accept(int id, uint32_t now) {
        lastId = id;
        lastMs = now;
        if (handled < 0xFFFF) {
            handled++;
        }
    }
};
