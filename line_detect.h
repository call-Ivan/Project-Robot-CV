#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

struct LineDetectConfig {
    bool adaptive;
    uint8_t fixedThreshold;
    bool darkLine;
    uint8_t minContrast;
    int nearRows;
    int farRows;
    bool farIsTop;
    int minRows;
    int minRunPx;
    int maxRunPx;
};

struct LineBand {
    bool ok;
    int16_t error;
    uint8_t rows;
    uint8_t width;
};

struct LineResult {
    bool contrastOk;
    uint8_t threshold;
    uint8_t contrast;
    LineBand nearBand;
    LineBand farBand;
};

namespace line_detect_detail {

const int kMaxRows = 240;

inline void histogramRows(const uint8_t* img, int w, int stride, int y0, int y1, uint32_t* hist) {
    for (int y = y0; y < y1; y++) {
        const uint8_t* row = img + static_cast<size_t>(y) * static_cast<size_t>(stride);
        for (int x = 0; x < w; x++) {
            hist[row[x]]++;
        }
    }
}

inline uint8_t otsu(const uint32_t* hist, uint8_t* darkMean, uint8_t* lightMean) {
    uint64_t total = 0;
    uint64_t sumAll = 0;
    for (int i = 0; i < 256; i++) {
        total += hist[i];
        sumAll += static_cast<uint64_t>(i) * hist[i];
    }
    *darkMean = 0;
    *lightMean = 0;
    if (total == 0) {
        return 128;
    }
    uint64_t wDark = 0;
    uint64_t sumDark = 0;
    float bestVar = -1.0f;
    int bestT = 128;
    for (int t = 0; t < 255; t++) {
        wDark += hist[t];
        sumDark += static_cast<uint64_t>(t) * hist[t];
        if (wDark == 0) {
            continue;
        }
        uint64_t wLight = total - wDark;
        if (wLight == 0) {
            break;
        }
        float mDark = static_cast<float>(sumDark) / static_cast<float>(wDark);
        float mLight = static_cast<float>(sumAll - sumDark) / static_cast<float>(wLight);
        float diff = mLight - mDark;
        float var = static_cast<float>(wDark) * static_cast<float>(wLight) * diff * diff;
        if (var > bestVar) {
            bestVar = var;
            bestT = t;
            *darkMean = static_cast<uint8_t>(mDark + 0.5f);
            *lightMean = static_cast<uint8_t>(mLight + 0.5f);
        }
    }
    return static_cast<uint8_t>(bestT);
}

inline void classMeans(const uint32_t* hist, uint8_t t, uint8_t* darkMean, uint8_t* lightMean) {
    uint64_t wDark = 0;
    uint64_t sDark = 0;
    uint64_t wLight = 0;
    uint64_t sLight = 0;
    for (int i = 0; i < 256; i++) {
        if (i <= t) {
            wDark += hist[i];
            sDark += static_cast<uint64_t>(i) * hist[i];
        } else {
            wLight += hist[i];
            sLight += static_cast<uint64_t>(i) * hist[i];
        }
    }
    *darkMean = wDark ? static_cast<uint8_t>(sDark / wDark) : 0;
    *lightMean = wLight ? static_cast<uint8_t>(sLight / wLight) : 255;
}

inline void sortSmall(int16_t* v, int n) {
    for (int i = 1; i < n; i++) {
        int16_t key = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > key) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = key;
    }
}

inline LineBand scanBand(const uint8_t* img, int w, int stride, int y0, int y1, uint8_t t,
                         const LineDetectConfig& cfg, int hintTwice) {
    int16_t centers[kMaxRows];
    int16_t widths[kMaxRows];
    int n = 0;
    for (int y = y0; y < y1 && n < kMaxRows; y++) {
        const uint8_t* row = img + static_cast<size_t>(y) * static_cast<size_t>(stride);
        int bestLen = 0;
        int bestStart = 0;
        int bestDist = 0;
        int runStart = -1;
        for (int x = 0; x <= w; x++) {
            bool on = false;
            if (x < w) {
                on = cfg.darkLine ? (row[x] <= t) : (row[x] > t);
            }
            if (on && runStart < 0) {
                runStart = x;
            } else if (!on && runStart >= 0) {
                int len = x - runStart;
                bool fits = len >= cfg.minRunPx && (cfg.maxRunPx <= 0 || len <= cfg.maxRunPx);
                if (fits) {
                    int twice = 2 * runStart + len - 1;
                    int dist = hintTwice >= 0 ? (twice > hintTwice ? twice - hintTwice : hintTwice - twice) : 0;
                    bool better = bestLen == 0 || (hintTwice >= 0 ? dist < bestDist : len > bestLen);
                    if (better) {
                        bestLen = len;
                        bestStart = runStart;
                        bestDist = dist;
                    }
                }
                runStart = -1;
            }
        }
        if (bestLen > 0) {
            centers[n] = static_cast<int16_t>(2 * bestStart + bestLen - 1);
            widths[n] = static_cast<int16_t>(bestLen);
            n++;
        }
    }
    LineBand band{false, 0, static_cast<uint8_t>(n > 255 ? 255 : n), 0};
    if (n < cfg.minRows || n == 0) {
        return band;
    }
    sortSmall(centers, n);
    sortSmall(widths, n);
    int twiceMedian = (n % 2) ? centers[n / 2] : (centers[n / 2 - 1] + centers[n / 2]) / 2;
    int twiceErr = twiceMedian - (w - 1);
    int err = twiceErr >= 0 ? (twiceErr + 1) / 2 : -((-twiceErr + 1) / 2);
    band.ok = true;
    band.error = static_cast<int16_t>(err);
    int wm = widths[n / 2];
    band.width = static_cast<uint8_t>(wm > 255 ? 255 : wm);
    return band;
}

inline int bandHint(const LineBand* prev, int w) {
    if (prev == nullptr || !prev->ok) {
        return -1;
    }
    int twice = 2 * prev->error + (w - 1);
    return twice < 0 ? -1 : twice;
}

}

inline LineResult detectLine(const uint8_t* img, int w, int h, int stride, const LineDetectConfig& cfg,
                             const LineResult* prev = nullptr) {
    using namespace line_detect_detail;
    LineResult res{};
    if (img == nullptr || w <= 0 || h <= 0 || stride < w) {
        return res;
    }
    int nearRows = cfg.nearRows < h ? cfg.nearRows : h;
    int farRows = cfg.farRows < h ? cfg.farRows : h;
    int nearY0 = cfg.farIsTop ? h - nearRows : 0;
    int nearY1 = cfg.farIsTop ? h : nearRows;
    int farY0 = cfg.farIsTop ? 0 : h - farRows;
    int farY1 = cfg.farIsTop ? farRows : h;

    uint32_t hist[256] = {0};
    histogramRows(img, w, stride, nearY0, nearY1, hist);
    if (farRows > 0) {
        histogramRows(img, w, stride, farY0, farY1, hist);
    }
    uint8_t darkMean = 0;
    uint8_t lightMean = 0;
    uint8_t t = cfg.fixedThreshold;
    if (cfg.adaptive) {
        t = otsu(hist, &darkMean, &lightMean);
    } else {
        classMeans(hist, t, &darkMean, &lightMean);
    }
    res.threshold = t;
    res.contrast = lightMean > darkMean ? static_cast<uint8_t>(lightMean - darkMean) : 0;
    res.contrastOk = res.contrast >= cfg.minContrast;
    if (!res.contrastOk) {
        return res;
    }
    res.nearBand = scanBand(img, w, stride, nearY0, nearY1, t, cfg, bandHint(prev ? &prev->nearBand : nullptr, w));
    if (farRows > 0) {
        res.farBand = scanBand(img, w, stride, farY0, farY1, t, cfg, bandHint(prev ? &prev->farBand : nullptr, w));
    }
    return res;
}

inline bool lineResultLost(const LineResult& r) {
    return !r.contrastOk || (!r.nearBand.ok && !r.farBand.ok);
}

inline int formatLinePacket(const LineResult& r, char* out, size_t cap) {
    if (lineResultLost(r)) {
        return snprintf(out, cap, "LOST\n");
    }
    char nearText[8];
    char farText[8];
    if (r.nearBand.ok) {
        snprintf(nearText, sizeof(nearText), "%d", static_cast<int>(r.nearBand.error));
    } else {
        snprintf(nearText, sizeof(nearText), "-");
    }
    if (r.farBand.ok) {
        snprintf(farText, sizeof(farText), "%d", static_cast<int>(r.farBand.error));
    } else {
        snprintf(farText, sizeof(farText), "-");
    }
    return snprintf(out, cap, "%s %s\n", nearText, farText);
}
