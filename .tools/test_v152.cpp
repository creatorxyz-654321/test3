// v15.2 offline tests: g++ -std=c++17 -O1 -I.. -o test_v152 test_v152.cpp && ./test_v152
// [1] Holding D while standing: the speed noise of the stepping feet hovers around the standing / moving threshold.
//     v15 rules (StepLegacy) snap the model; the continuous model (Step) must not.
// [2] The model's own yaw rate never exceeds heading rate + a bounded catch-up; no frame-to-frame jump larger than the bound.
// [3] Switching the effect off (vehicle / mouse aim while moving) unwinds at a bounded rate.
// [4] Aiming standing still: lag bounded by AimMaxLag; goes to 0 when the speed rises (moving aim is off).
#include "../mm_legmatch.h"
#include <stdio.h>
#include <stdlib.h>
using namespace mmleg;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { ++g_fail; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static float Rnd(float a, float b) { return a + (b - a) * (rand() / (float)RAND_MAX); }

struct Run { float maxJump; float maxLag; float finalLag; };
// heading turns at 'rate' deg/s for 'secs'; speed = base + noise (feet stepping)
static Run Sim(bool legacy, float rate, float spBase, float spNoise, float secs, float dt, bool movingAllowed) {
    tip::Cfg c; steer::Cfg sc; tip::State s; Run r = { 0, 0, 0 };
    float heading = 0, prevModel = 0; bool first = true;
    srand(7);
    for (float t = 0; t < secs; t += dt) {
        float dh = rate * dt; heading += dh;
        float sp = spBase + Rnd(-spNoise, spNoise); if (sp < 0) sp = 0;
        if (legacy) tip::StepLegacy(s, c, sc, dh, sp, false, movingAllowed, dt);
        else        tip::Step(s, c, sc, dh, sp, tip::MODE_NORMAL, movingAllowed, dt);
        float model = heading + s.lag;
        if (!first) { float j = fabsf((model - prevModel) - dh); if (j > r.maxJump) r.maxJump = j; }   // change of the model's yaw beyond the heading's own change
        first = false; prevModel = model;
        if (fabsf(s.lag) > r.maxLag) r.maxLag = fabsf(s.lag);
    }
    r.finalLag = s.lag; return r;
}
int main() {
    printf("[1] hold D standing, speed noise around the 1.5 m/s threshold\n");
    const float rates[3] = { 120.0f, 240.0f, 360.0f };
    for (int i = 0; i < 3; ++i) {
        Run a = Sim(true,  rates[i], 1.5f, 0.5f, 4.0f, 0.02f, true);
        Run b = Sim(false, rates[i], 1.5f, 0.5f, 4.0f, 0.02f, true);
        printf("  turn %3.0f deg/s: v15 worst one-frame jump %6.2f deg (lag up to %.0f) | v15.2 %5.2f deg (lag up to %.0f)\n", rates[i], a.maxJump, a.maxLag, b.maxJump, b.maxLag);
        CHECK(b.maxJump < 6.0f, "v15.2 jumps %.2f deg in one frame at %.0f deg/s", b.maxJump, rates[i]);
        CHECK(a.maxJump > b.maxJump * 2.0f || a.maxJump < 6.0f, "comparison");
    }
    {   Run a = Sim(true, 240.0f, 1.5f, 0.5f, 4.0f, 0.02f, true);
        CHECK(a.maxJump > 10.0f, "the v15 rules should reproduce the snap (got %.2f deg)", a.maxJump); }
    printf("[1b] standing hold, no speed noise: lag settles at rate * SmoothTime\n");
    {   Run b = Sim(false, 240.0f, 0.0f, 0.0f, 4.0f, 0.02f, true);
        printf("  240 deg/s: final lag %.1f deg (expected ~%.1f)\n", b.finalLag, -240.0f * 0.14f);
        CHECK(fabsf(b.finalLag + 240.0f * 0.14f) < 6.0f, "lag %.1f", b.finalLag); }
    printf("[1c] frame-rate independence (30 / 60 / 144 fps) at 240 deg/s with noise\n");
    {   float dts[3] = { 1.0f / 30, 1.0f / 60, 1.0f / 144 };
        for (int i = 0; i < 3; ++i) { Run b = Sim(false, 240.0f, 1.5f, 0.5f, 4.0f, dts[i], true); printf("  dt=%.4f: worst jump %.2f deg\n", dts[i], b.maxJump); CHECK(b.maxJump < 8.0f, "dt %.4f jump %.2f", dts[i], b.maxJump); } }
    printf("[1d] standing -> walking while holding D (speed ramps 0 -> 3 m/s in 0.5 s)\n");
    {   tip::Cfg c; steer::Cfg sc; tip::State s; float prev = 0, heading = 0, worst = 0; bool first = true;
        for (float t = 0; t < 3.0f; t += 0.02f) {
            float sp = t < 1.0f ? 0.0f : (t < 1.5f ? (t - 1.0f) * 6.0f : 3.0f); float dh = 240.0f * 0.02f; heading += dh;
            tip::Step(s, c, sc, dh, sp, tip::MODE_NORMAL, true, 0.02f);
            float model = heading + s.lag; if (!first) { float j = fabsf(model - prev - dh); if (j > worst) worst = j; } first = false; prev = model; }
        printf("  worst one-frame jump %.2f deg\n", worst); CHECK(worst < 6.0f, "jump %.2f", worst); }
    printf("[3] switched off (vehicle / aim while moving): bounded unwind\n");
    {   tip::Cfg c; steer::Cfg sc; tip::State s; s.lag = -40.0f; s.init = true; s.spF = 0; float worst = 0, prev = s.lag;
        for (int i = 0; i < 100; ++i) { tip::Step(s, c, sc, 0.0f, 0.0f, tip::MODE_OFF, true, 0.02f); float st = fabsf(s.lag - prev); if (st > worst) worst = st; prev = s.lag; }
        printf("  worst per-frame step %.2f deg (limit %.2f), final lag %.3f\n", worst, c.offRate * 0.02f, s.lag);
        CHECK(worst <= c.offRate * 0.02f + 1e-3f, "step %.2f", worst); CHECK(fabsf(s.lag) < 0.5f, "final %.2f", s.lag); }
    printf("[4] aim standing still\n");
    {   tip::Cfg c; steer::Cfg sc; tip::State s; float worst = 0;
        for (float t = 0; t < 3.0f; t += 0.02f) { tip::Step(s, c, sc, 3.0f, 0.0f, tip::MODE_AIM_IDLE, true, 0.02f); if (fabsf(s.lag) > worst) worst = fabsf(s.lag); }
        printf("  150 deg/s mouse turn: lag peak %.1f deg (cap %.0f)\n", worst, c.aimMaxLag); CHECK(worst <= c.aimMaxLag + 3.0f, "aim lag %.1f", worst);
        for (float t = 0; t < 1.5f; t += 0.02f) tip::Step(s, c, sc, 0.0f, 4.0f, tip::MODE_AIM_IDLE, true, 0.02f);
        printf("  after 1.5 s at 4 m/s: lag %.2f\n", s.lag); CHECK(fabsf(s.lag) < 1.0f, "lag %.2f", s.lag); }
    printf("[5] moving turn still trails the heading (200 deg/s sprint, ~lag %0.f deg expected)\n", 18.0f);
    {   Run b = Sim(false, 200.0f, 9.0f, 0.2f, 3.0f, 0.02f, true); printf("  lag up to %.1f deg, final %.1f\n", b.maxLag, b.finalLag); CHECK(b.maxLag < 30.0f && b.maxLag > 8.0f, "lag %.1f", b.maxLag); }
    printf("%s (%d failure(s))\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
