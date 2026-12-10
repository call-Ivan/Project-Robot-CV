#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "../marker_rules.h"
#include "../line_protocol.h"
#include "../motor_mix.h"
#include "../line_pid.h"
#include "../remote_link.h"
#include "../assist_plan.h"
#include "../line_cam/line_detect.h"

static int failures = 0;
static int checks = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        checks++;                                                            \
        if (!(cond)) {                                                       \
            failures++;                                                      \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
        }                                                                    \
    } while (0)

#define CHECK_EQ(a, b)                                                       \
    do {                                                                     \
        checks++;                                                            \
        long _a = static_cast<long>(a);                                      \
        long _b = static_cast<long>(b);                                      \
        if (_a != _b) {                                                      \
            failures++;                                                      \
            std::printf("FAIL %s:%d  %s == %s  (%ld vs %ld)\n", __FILE__,    \
                        __LINE__, #a, #b, _a, _b);                           \
        }                                                                    \
    } while (0)

static void testMarkerRules() {
    static const MarkerRule RULES[] = {
        {1, 3000, FlashAct::On},
        {4, 0, FlashAct::Toggle},
        {7, MARKER_HOLD, FlashAct::Keep},
    };
    const int n = 3;
    CHECK(markerRulesValid(RULES, n));
    CHECK(findMarkerRule(RULES, n, 4) == &RULES[1]);
    CHECK(findMarkerRule(RULES, n, 2) == nullptr);
    CHECK(findMarkerRule(nullptr, 0, 1) == nullptr);

    MarkerLog log;
    CHECK(log.classify(RULES, n, 2, 0, 10000) == MarkerVerdict::Unknown);
    CHECK(log.classify(RULES, n, 1, 100, 10000) == MarkerVerdict::Act);
    log.accept(1, 100);
    CHECK_EQ(log.handled, 1);
    CHECK_EQ(log.lastId, 1);
    CHECK(log.classify(RULES, n, 1, 5000, 10000) == MarkerVerdict::Repeat);
    CHECK(log.classify(RULES, n, 4, 5000, 10000) == MarkerVerdict::Act);
    CHECK(log.classify(RULES, n, 1, 10100, 10000) == MarkerVerdict::Act);
    log.accept(4, 6000);
    CHECK(log.classify(RULES, n, 1, 7000, 10000) == MarkerVerdict::Act);
    MarkerLog w;
    w.accept(1, 0xFFFFFF00u);
    CHECK(w.classify(RULES, n, 1, 0x00000100u, 10000) == MarkerVerdict::Repeat);

    CHECK(flashAfter(FlashAct::On, false));
    CHECK(!flashAfter(FlashAct::Off, true));
    CHECK(flashAfter(FlashAct::Toggle, false));
    CHECK(!flashAfter(FlashAct::Toggle, true));
    CHECK(flashAfter(FlashAct::Keep, true));
    CHECK(!flashAfter(FlashAct::Keep, false));

    static const MarkerRule DUP[] = {{1, 0, FlashAct::On}, {1, 0, FlashAct::Off}};
    CHECK(!markerRulesValid(DUP, 2));
    static const MarkerRule NEG[] = {{-1, 0, FlashAct::On}};
    CHECK(!markerRulesValid(NEG, 1));
    CHECK(markerRulesValid(RULES, 0));
    CHECK(std::strcmp(markerVerdictName(MarkerVerdict::Repeat), "REPEAT") == 0);
}

static void testLineProtocol() {
    LinePacket p{};
    CHECK(parseLinePacket("LOST", &p));
    CHECK(p.lost);

    CHECK(parseLinePacket("-12 7", &p));
    CHECK(!p.lost && p.nearOk && p.farOk);
    CHECK_EQ(p.nearErr, -12);
    CHECK_EQ(p.farErr, 7);

    CHECK(parseLinePacket("5 -", &p));
    CHECK(p.nearOk && !p.farOk);
    CHECK_EQ(p.nearErr, 5);

    CHECK(parseLinePacket("- -30", &p));
    CHECK(!p.nearOk && p.farOk && !p.lost);
    CHECK_EQ(p.farErr, -30);

    CHECK(parseLinePacket("- -", &p));
    CHECK(p.lost);

    CHECK(parseLinePacket("42", &p));
    CHECK(p.nearOk && !p.farOk);
    CHECK_EQ(p.nearErr, 42);

    CHECK(parseLinePacket("NOCAM", &p));
    CHECK(p.lost && p.fault);
    CHECK(parseLinePacket("LOST", &p));
    CHECK(!p.fault);

    LinePacket keep{false, false, true, true, 1, 2};
    CHECK(!parseLinePacket("", &keep));
    CHECK(!parseLinePacket("abc", &keep));
    CHECK(!parseLinePacket("1 2 3", &keep));
    CHECK(!parseLinePacket("1x", &keep));
    CHECK(!parseLinePacket("99999", &keep));
    CHECK(!parseLinePacket("LOSTX", &keep));
    CHECK_EQ(keep.nearErr, 1);
}

static void testMotorMix() {
    MotorShape s{140, 60, 15};
    CHECK_EQ(shapePwm(0, s), 0);
    CHECK_EQ(shapePwm(10, s), 0);
    CHECK_EQ(shapePwm(-14, s), 0);
    CHECK_EQ(shapePwm(15, s), 60);
    CHECK_EQ(shapePwm(-15, s), -60);
    CHECK_EQ(shapePwm(140, s), 140);
    CHECK_EQ(shapePwm(500, s), 140);
    CHECK_EQ(shapePwm(-500, s), -140);

    int prev = 0;
    for (int e = 15; e <= 160; e++) {
        int v = shapePwm(e, s);
        CHECK(v >= prev);
        prev = v;
    }
    CHECK(shapePwm(30, s) > shapePwm(20, s));

    int16_t l = 0;
    int16_t r = 0;
    mixDifferential(115, 0, s, &l, &r);
    CHECK_EQ(l, r);

    mixDifferential(130, 30, s, &l, &r);
    CHECK_EQ(l, 140);
    CHECK_EQ(r, shapePwm(80, s));
    mixDifferential(130, -30, s, &l, &r);
    CHECK_EQ(l, shapePwm(80, s));
    CHECK_EQ(r, 140);

    int16_t l1, r1, l2, r2;
    mixDifferential(115, 40, s, &l1, &r1);
    mixDifferential(115, 60, s, &l2, &r2);
    CHECK(r2 < r1);

    mixDifferential(115, 90, s, &l, &r);
    CHECK_EQ(l, 140);
    CHECK(r < 0);
}

static void testManualMix() {
    MotorShape s{140, 60, 15};
    int16_t l = 0;
    int16_t r = 0;
    manualMix(0, 0, 90, 90, 100, s, &l, &r);
    CHECK_EQ(l, 0);
    CHECK_EQ(r, 0);
    manualMix(100, 0, 90, 90, 100, s, &l, &r);
    CHECK(l == r && l == shapePwm(90, s));
    manualMix(-100, 0, 90, 90, 100, s, &l, &r);
    CHECK(l == r && l < 0);
    manualMix(0, 100, 90, 90, 100, s, &l, &r);
    CHECK(l > 0 && r < 0 && l == -r);
    manualMix(100, 100, 90, 90, 100, s, &l, &r);
    CHECK_EQ(l, shapePwm(90, s));
    CHECK_EQ(r, 0);
    manualMix(100, 0, 90, 90, 0, s, &l, &r);
    CHECK_EQ(l, 0);
    CHECK_EQ(r, 0);
    manualMix(100, 50, 90, 90, 0, s, &l, &r);
    CHECK(l > 0 && r < 0);
    manualMix(-100, 0, 90, 90, 0, s, &l, &r);
    CHECK(l < 0 && r < 0);
    manualMix(100, 0, 100, 90, 50, s, &l, &r);
    CHECK(l == r && l == shapePwm(50, s));
    manualMix(-100, 0, 100, 90, 50, s, &l, &r);
    CHECK(l == r && l == shapePwm(-100, s));
    manualMix(120, -120, 140, 90, 100, s, &l, &r);
    CHECK(l <= 140 && r <= 140);
    MotorShape full{255, 60, 15};
    manualMix(100, 0, 255, 180, 100, full, &l, &r);
    CHECK_EQ(l, 255);
    CHECK_EQ(r, 255);

    CHECK_EQ(forwardLimitPct(false, 0, 20, 60, 0), 100);
    CHECK_EQ(forwardLimitPct(true, 80, 20, 60, 0), 100);
    CHECK_EQ(forwardLimitPct(true, 60, 20, 60, 0), 100);
    CHECK_EQ(forwardLimitPct(true, 40, 20, 60, 0), 50);
    CHECK_EQ(forwardLimitPct(true, 20, 20, 60, 0), 0);
    CHECK_EQ(forwardLimitPct(true, 5, 20, 60, 0), 0);
    CHECK_EQ(forwardLimitPct(true, 5, 20, 60, 40), 40);
    CHECK_EQ(forwardLimitPct(true, 40, 20, 60, 40), 70);
    CHECK_EQ(forwardLimitPct(true, 40, 20, 60, 150), 100);
    for (int cm = 0; cm < 80; cm++) {
        CHECK(forwardLimitPct(true, cm, 20, 60, 0) <= forwardLimitPct(true, cm + 1, 20, 60, 0));
    }
}

static void testPid() {
    PidConfig c{1.0f, 0.0f, 0.1f, 100.0f, 90.0f, 0.05f, false};
    LinePid pid;
    LineSteer s{10.0f, BAND_NEAR | BAND_FAR};
    CHECK(std::fabs(pid.update(c, s) - 10.0f) < 1e-3f);
    s.e = 15.0f;
    CHECK(std::fabs(pid.update(c, s) - (15.0f + 0.1f * 5.0f / 0.05f)) < 1e-3f);
    LineSteer onlyNear{40.0f, BAND_NEAR};
    CHECK(std::fabs(pid.update(c, onlyNear) - 40.0f) < 1e-3f);
    LineSteer big{500.0f, BAND_NEAR};
    CHECK(std::fabs(pid.update(c, big) - 90.0f) < 1e-3f);
    pid.reset();
    CHECK(pid.fresh);
    c.invert = true;
    CHECK(std::fabs(pid.update(c, s) + 15.0f) < 1e-3f);

    LinePacket p{false, false, true, true, -10, 20};
    LineSteer st{};
    CHECK(lineSteerError(p, 0.5f, false, &st));
    CHECK(std::fabs(st.e - 5.0f) < 1e-3f);
    CHECK_EQ(st.bands, BAND_NEAR | BAND_FAR);
    CHECK(lineSteerError(p, 0.5f, true, &st));
    CHECK(std::fabs(st.e + 5.0f) < 1e-3f);
    LinePacket lost{true, false, false, false, 0, 0};
    CHECK(!lineSteerError(lost, 0.5f, false, &st));

    CHECK_EQ(baseSpeedFor(0.0f, 115, 80, 40.0f), 115);
    CHECK_EQ(baseSpeedFor(-20.0f, 115, 80, 40.0f), 98);
    CHECK_EQ(baseSpeedFor(40.0f, 115, 80, 40.0f), 80);
    CHECK_EQ(baseSpeedFor(99.0f, 115, 80, 40.0f), 80);
    for (int e = 0; e < 60; e++) {
        int a = baseSpeedFor(static_cast<float>(e), 115, 80, 40.0f);
        int b = baseSpeedFor(static_cast<float>(e + 1), 115, 80, 40.0f);
        CHECK(a - b <= 1 && a >= b);
    }
}

static void testAlongRobot() {
    LinePacket on{false, false, true, true, 3, 8};
    CHECK(lineAlongRobot(on, 10, 30));
    LinePacket skew{false, false, true, true, 3, 40};
    CHECK(!lineAlongRobot(skew, 10, 30));
    LinePacket nearOnly{false, false, true, false, 0, 0};
    CHECK(!lineAlongRobot(nearOnly, 10, 30));
    LinePacket aside{false, false, true, true, 50, 52};
    CHECK(!lineAlongRobot(aside, 10, 30));
}

static void testRemoteLink() {
    using namespace remote_link;
    Control c{0x5A, 7, -100, 55, static_cast<uint8_t>(2 | CONTROL_ARC), 1, 2, 3, 250, 3987};
    uint8_t buf[MAX_LEN];
    CHECK_EQ(encodeControl(c, buf, sizeof(buf)), CONTROL_LEN);
    CHECK_EQ(buf[2], 2);
    Control d{};
    CHECK(decodeControl(buf, CONTROL_LEN, 0x5A, &d));
    CHECK_EQ(d.seq, 7);
    CHECK_EQ(d.throttle, -100);
    CHECK_EQ(d.turn, 55);
    CHECK_EQ(speedLevel(d.flags), 2);
    CHECK((d.flags & CONTROL_ARC) != 0);
    CHECK_EQ(d.flashCount, 250);
    CHECK_EQ(d.battMv, 3987);
    CHECK_EQ(speedLevel(3), 2);
    CHECK(!decodeControl(buf, CONTROL_LEN, 0x5B, &d));
    CHECK(!decodeControl(buf, CONTROL_LEN - 1, 0x5A, &d));
    buf[2] = 1;
    CHECK(!decodeControl(buf, CONTROL_LEN, 0x5A, &d));
    buf[2] = VERSION;
    buf[3] = TYPE_STATUS;
    CHECK(!decodeControl(buf, CONTROL_LEN, 0x5A, &d));
    CHECK_EQ(encodeControl(c, buf, CONTROL_LEN - 1), 0);
    encodeControl(c, buf, sizeof(buf));
    buf[HEADER_LEN + 1] = static_cast<uint8_t>(-128);
    CHECK(decodeControl(buf, CONTROL_LEN, 0x5A, &d));
    CHECK_EQ(d.throttle, -100);

    Status s{};
    s.group = 0x5A;
    s.state = WS_MANUAL;
    s.markers = 3;
    s.lastMarker = -1;
    s.flags = STATUS_MANUAL | STATUS_ARMED;
    s.flags2 = STATUS2_FLASH | STATUS2_ARC;
    s.sonarCm = 123;
    s.leftPct = -100;
    s.rightPct = 57;
    std::memcpy(s.detail, "LINE_LOST_AFTER_AVOID", DETAIL_LEN);
    s.detail[DETAIL_LEN] = '\0';
    CHECK_EQ(encodeStatus(s, buf, sizeof(buf)), STATUS_LEN);
    Status t{};
    CHECK(decodeStatus(buf, STATUS_LEN, 0x5A, &t));
    CHECK_EQ(t.state, WS_MANUAL);
    CHECK_EQ(t.markers, 3);
    CHECK_EQ(t.lastMarker, -1);
    CHECK_EQ(t.sonarCm, 123);
    CHECK_EQ(t.flags, STATUS_MANUAL | STATUS_ARMED);
    CHECK_EQ(t.flags2, STATUS2_FLASH | STATUS2_ARC);
    CHECK_EQ(t.leftPct, -100);
    CHECK_EQ(t.rightPct, 57);
    CHECK(std::strcmp(t.detail, "LINE_LOST_AFTER_") == 0);
    CHECK(std::strcmp(wireStateName(t.state), "MANUAL") == 0);
    CHECK(!decodeStatus(buf, STATUS_LEN - 1, 0x5A, &t));
    buf[HEADER_LEN] = 200;
    CHECK(decodeStatus(buf, STATUS_LEN, 0x5A, &t));
    CHECK_EQ(t.state, WS_ERROR);
    s.leftPct = 120;
    encodeStatus(s, buf, sizeof(buf));
    CHECK(decodeStatus(buf, STATUS_LEN, 0x5A, &t));
    CHECK_EQ(t.leftPct, 100);

    PressTracker pt;
    Control k{0x5A, 0, 0, 0, 0, 5, 9, 1, 0, 0};
    PressTracker::Edges e = pt.update(k);
    CHECK(!e.mode && !e.stop && !e.cont && !e.flash);
    k.modeCount = 6;
    e = pt.update(k);
    CHECK(e.mode && !e.stop);
    e = pt.update(k);
    CHECK(!e.mode);
    k.stopCount = 10;
    k.contCount = 2;
    k.flashCount = 1;
    e = pt.update(k);
    CHECK(e.stop && e.cont && e.flash && !e.mode);
    pt.forget();
    k.flashCount = 2;
    e = pt.update(k);
    CHECK(!e.flash);
}

struct Frame {
    int w;
    int h;
    std::vector<uint8_t> px;
    Frame(int w_, int h_, uint8_t fill) : w(w_), h(h_), px(static_cast<size_t>(w_ * h_), fill) {}
    uint8_t& at(int x, int y) { return px[static_cast<size_t>(y * w + x)]; }
};

static LineDetectConfig defaultCfg() {
    return LineDetectConfig{true, 100, true, 50, 40, 40, true, 6, 3, 60};
}

static void drawLine(Frame& f, float xTop, float xBottom, int width, uint8_t value) {
    for (int y = 0; y < f.h; y++) {
        float t = static_cast<float>(y) / static_cast<float>(f.h - 1);
        float cx = xTop + (xBottom - xTop) * t;
        int x0 = static_cast<int>(std::lround(cx - width / 2.0f));
        for (int x = x0; x < x0 + width; x++) {
            if (x >= 0 && x < f.w) {
                f.at(x, y) = value;
            }
        }
    }
}

static void addNoise(Frame& f, int amp, unsigned seed) {
    std::srand(seed);
    for (auto& p : f.px) {
        int v = static_cast<int>(p) + (std::rand() % (2 * amp + 1)) - amp;
        p = static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
    }
}

static void testDetectCentered() {
    Frame f(160, 120, 200);
    drawLine(f, 79.5f, 79.5f, 12, 40);
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, defaultCfg());
    CHECK(r.contrastOk);
    CHECK(r.nearBand.ok && r.farBand.ok);
    CHECK(std::abs(r.nearBand.error) <= 1);
    CHECK(std::abs(r.farBand.error) <= 1);
    char buf[24];
    formatLinePacket(r, buf, sizeof(buf));
    LinePacket p{};
    buf[std::strlen(buf) - 1] = '\0';
    CHECK(parseLinePacket(buf, &p));
    CHECK(p.nearOk && p.farOk);
}

static void testDetectOffsetAndNoise() {
    Frame f(160, 120, 190);
    drawLine(f, 110.0f, 110.0f, 14, 50);
    addNoise(f, 20, 1);
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, defaultCfg());
    CHECK(r.nearBand.ok);
    CHECK(std::abs(r.nearBand.error - 30) <= 2);
    CHECK(std::abs(r.farBand.error - 30) <= 2);
}

static void testDetectDiagonal() {
    Frame f(160, 120, 200);
    drawLine(f, 120.0f, 60.0f, 12, 40);
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, defaultCfg());
    CHECK(r.nearBand.ok && r.farBand.ok);
    CHECK(r.farBand.error > r.nearBand.error + 20);

    LineDetectConfig flipped = defaultCfg();
    flipped.farIsTop = false;
    LineResult rf = detectLine(f.px.data(), f.w, f.h, f.w, flipped);
    CHECK(rf.nearBand.error > rf.farBand.error + 20);
}

static void testDetectNoLine() {
    Frame plain(160, 120, 180);
    addNoise(plain, 10, 2);
    LineResult r = detectLine(plain.px.data(), plain.w, plain.h, plain.w, defaultCfg());
    CHECK(lineResultLost(r));

    Frame vig(160, 120, 0);
    for (int y = 0; y < vig.h; y++) {
        for (int x = 0; x < vig.w; x++) {
            float dx = (x - 79.5f) / 80.0f;
            float dy = (y - 59.5f) / 60.0f;
            vig.at(x, y) = static_cast<uint8_t>(200.0f - 35.0f * (dx * dx + dy * dy));
        }
    }
    LineResult rv = detectLine(vig.px.data(), vig.w, vig.h, vig.w, defaultCfg());
    CHECK(lineResultLost(rv));

    char buf[24];
    formatLinePacket(rv, buf, sizeof(buf));
    CHECK(std::strcmp(buf, "LOST\n") == 0);
}

static void testDetectHorizontal() {
    Frame f(160, 120, 200);
    for (int y = 95; y < 110; y++) {
        for (int x = 0; x < f.w; x++) {
            f.at(x, y) = 40;
        }
    }
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, defaultCfg());
    CHECK(!r.nearBand.ok);
    CHECK(!r.farBand.ok);

    LineDetectConfig noLimit = defaultCfg();
    noLimit.maxRunPx = 0;
    LineResult r0 = detectLine(f.px.data(), f.w, f.h, f.w, noLimit);
    CHECK(r0.nearBand.ok);
}

static void testDetectFollowsLine() {
    Frame f(160, 120, 200);
    drawLine(f, 40.0f, 40.0f, 12, 40);
    drawLine(f, 120.0f, 120.0f, 30, 40);
    LineResult first = detectLine(f.px.data(), f.w, f.h, f.w, defaultCfg());
    CHECK(first.nearBand.ok);
    CHECK(std::abs(first.nearBand.error - (120 - 79.5)) <= 2);
    CHECK(first.nearBand.width >= 28 && first.nearBand.width <= 32);

    LineResult prev{};
    prev.nearBand = LineBand{true, static_cast<int16_t>(40 - 80), 40, 12};
    prev.farBand = LineBand{true, static_cast<int16_t>(40 - 80), 40, 12};
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, defaultCfg(), &prev);
    CHECK(std::abs(r.nearBand.error - (40 - 79.5)) <= 2);
    CHECK(std::abs(r.farBand.error - (40 - 79.5)) <= 2);
    CHECK(r.nearBand.width >= 11 && r.nearBand.width <= 13);
}

static void testDetectLightLine() {
    Frame f(160, 120, 40);
    drawLine(f, 50.0f, 50.0f, 12, 220);
    LineDetectConfig c = defaultCfg();
    c.darkLine = false;
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, c);
    CHECK(r.nearBand.ok);
    CHECK(std::abs(r.nearBand.error - (50 - 79.5)) <= 2);
}

static void testDetectFixedThreshold() {
    Frame f(160, 120, 200);
    drawLine(f, 30.0f, 30.0f, 10, 40);
    LineDetectConfig c = defaultCfg();
    c.adaptive = false;
    c.fixedThreshold = 100;
    LineResult r = detectLine(f.px.data(), f.w, f.h, f.w, c);
    CHECK_EQ(r.threshold, 100);
    CHECK(r.nearBand.ok);
    CHECK(std::abs(r.nearBand.error - (30 - 79.5)) <= 2);
}

static void testAssistPlan() {
    AssistGeom g{20.0f, 25.0f, 25.0f, 25.0f, 8.0f, 20.0f};
    AssistPlan p = planAssist(g);
    float sweep = std::sqrt(12.5f * 12.5f + 10.0f * 10.0f);
    CHECK(std::fabs(p.sweepCm - sweep) < 0.01f);
    CHECK(p.backCm == 0.0f);
    CHECK(std::fabs(p.sideCm - (12.5f + 10.0f + 8.0f)) < 0.01f);
    CHECK(std::fabs(p.passCm - (20.0f + 25.0f + 25.0f + 8.0f)) < 0.01f);
    CHECK(std::fabs(p.sideFreeCm - (p.sideCm + 8.0f)) < 0.01f);

    float edgeGap = p.sideCm - 10.0f - 12.5f;
    CHECK(std::fabs(edgeGap - 8.0f) < 0.01f);

    float dx = p.sideCm - 12.5f;
    float dy = 12.5f + 8.0f;
    CHECK(std::sqrt(dx * dx + dy * dy) > p.sweepCm);

    g.gapCm = 3.0f;
    p = planAssist(g);
    CHECK(p.backCm > 0.0f);
    CHECK(std::fabs((g.gapCm + p.backCm + 12.5f) - (p.sweepCm + 8.0f)) < 0.01f);
    CHECK(std::fabs(p.passCm - (3.0f + p.backCm + 25.0f + 25.0f + 8.0f)) < 0.01f);

    CHECK_EQ(legMs(25.0f, 25.0f), 1000ul);
    CHECK_EQ(legMs(90.0f, 180.0f), 500ul);
    CHECK_EQ(legMs(0.0f, 25.0f), 0ul);
    CHECK_EQ(legMs(10.0f, 0.0f), 0ul);
}

int main() {
    testAssistPlan();
    testMarkerRules();
    testLineProtocol();
    testMotorMix();
    testManualMix();
    testPid();
    testAlongRobot();
    testRemoteLink();
    testDetectCentered();
    testDetectOffsetAndNoise();
    testDetectDiagonal();
    testDetectNoLine();
    testDetectHorizontal();
    testDetectFollowsLine();
    testDetectLightLine();
    testDetectFixedThreshold();
    std::printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
