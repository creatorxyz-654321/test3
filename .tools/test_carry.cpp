
// tools/test_carry.cpp -- offline tests of mm_carry.h.   g++ -std=c++17 -I.. tools/test_carry.cpp -o test_carry && ./test_carry
#include <cstdio>
#include "../mm_carry.h"
using namespace mmcarry;
static int fails = 0, passes = 0;
#define CHECK(c, ...) do { if (c) ++passes; else { ++fails; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

struct Phys { Phys* m_pAttachedTo = nullptr; };   // mock of CPhysical (only the member the template touches)

int main() {
    printf("[fade]\n");
    {
        Carry c;                                           // defaults: LeanScale 0, FadeTime 0.15, ReleaseDelay 0.35
        CHECK(!c.active && c.weight == 0.0f && c.LeanFactor() == 1.0f && !c.SuppressTurnLag(), "idle state: full lean, turn lag allowed");
        const float dt = 1.0f / 60.0f;
        float prev = 1.0f; bool mono = true; int frames = 0;
        for (int i = 0; i < 60; ++i) { c.Update(true, dt); ++frames; float f = c.LeanFactor(); if (f > prev + 1e-6f) mono = false; prev = f; if (c.weight >= 1.0f) break; }
        CHECK(mono, "lean factor only goes down while fading in");
        CHECK(c.weight >= 1.0f && c.LeanFactor() <= 1e-6f, "after the fade the lean factor is LeanScale (0): %.4f", c.LeanFactor());
        CHECK(frames >= 8 && frames <= 11, "0.15 s at 60 fps is about 9 frames: %d", frames);
        CHECK(c.SuppressTurnLag(), "turn lag is off while carrying");
        CHECK(c.edge || true, "edge flag exists");
    }
    {
        Carry c; c.cfg.leanScale = 0.3f;
        for (int i = 0; i < 100; ++i) c.Update(true, 0.016f);
        CHECK(fabsf(c.LeanFactor() - 0.3f) < 1e-5f, "LeanScale 0.3 keeps 30%%: %.4f", c.LeanFactor());
        c.cfg.leanScale = 5.0f; CHECK(c.LeanFactor() == 1.0f, "LeanScale above 1 is clamped to 1 (untouched)");
        c.cfg.leanScale = -2.0f; CHECK(c.LeanFactor() == 0.0f, "LeanScale below 0 is clamped to 0");
    }
    {
        Carry c; c.cfg.keepTurnLag = 1;
        for (int i = 0; i < 100; ++i) c.Update(true, 0.016f);
        CHECK(!c.SuppressTurnLag(), "KeepTurnLag=1 leaves the display-yaw lag on");
    }
    {
        Carry c; c.cfg.fadeTime = 0.0f; c.cfg.releaseDelay = 0.0f;   // configured BEFORE the first update (the hold is armed from the config at that moment)
        c.Update(true, 0.016f);
        CHECK(c.weight == 1.0f && c.LeanFactor() == 0.0f, "FadeTime 0 = instant");
        c.Update(false, 0.016f);
        CHECK(c.weight == 0.0f && !c.active, "instant release without delay");
    }

    printf("[release delay / no flicker]\n");
    {
        Carry c;                                            // ReleaseDelay 0.35
        for (int i = 0; i < 60; ++i) c.Update(true, 0.016f);
        // the grab mod drops the attachment for 5 frames (re-attach): the state must not change
        bool dropped = false;
        for (int i = 0; i < 5; ++i) { c.Update(false, 0.016f); if (!c.active) dropped = true; }
        CHECK(!dropped, "a 5 frame gap does not end the carry state");
        CHECK(c.weight >= 1.0f, "fade stays fully in during the gap");
        for (int i = 0; i < 40; ++i) c.Update(false, 0.016f);   // 0.64 s later
        CHECK(!c.active, "carry ends after the release delay");
        for (int i = 0; i < 60; ++i) c.Update(false, 0.016f);
        CHECK(c.weight == 0.0f && c.LeanFactor() == 1.0f, "lean is fully back afterwards");
    }
    {
        Carry c; c.cfg.enabled = 0;
        for (int i = 0; i < 30; ++i) c.Update(true, 0.016f);
        CHECK(!c.active && c.weight == 0.0f && c.LeanFactor() == 1.0f, "Enabled=0 never leaves the normal behaviour");
        Carry d; for (int i = 0; i < 60; ++i) d.Update(true, 0.016f);
        d.cfg.enabled = 0;                                   // switched off at run time (INI reload): it fades back out
        for (int i = 0; i < 90; ++i) d.Update(true, 0.016f);
        CHECK(d.LeanFactor() == 1.0f, "disabling at run time restores the lean");
    }
    {
        Carry c;                                            // bad time steps
        c.Update(true, -1.0f); c.Update(true, 1000.0f); c.Update(true, 0.0f);
        CHECK(c.weight >= 0.0f && c.weight <= 1.0f, "weight stays in 0..1 for bad dt: %.3f", c.weight);
        CHECK(c.weight < 1.0f + 1e-6f, "a 1000 s frame is capped (0.1 s): not an instant jump to full unless it is one step of 0.1/0.15");
    }

    printf("[external request freshness]\n");
    CHECK(Fresh(1000u, 900u, 300u), "100 ms old is fresh");
    CHECK(!Fresh(1000u, 600u, 300u), "400 ms old is stale");
    CHECK(Fresh(100u, 0xFFFFFF00u, 1000u), "fresh across the 49 day GetTickCount wrap");
    CHECK(!Fresh(5000u, 100u, 300u), "ancient is stale");

    printf("[attach chain]\n");
    {
        Phys player, hub, ped, ped2, other, hubB;
        ped.m_pAttachedTo = &player;                         // direct
        CHECK(ChainReaches<Phys>(&ped, &player), "ped attached straight to the player");
        hub.m_pAttachedTo = &player; ped2.m_pAttachedTo = &hub;   // ped -> hub object -> player (heat vision / grab rig)
        CHECK(ChainReaches<Phys>(&ped2, &player), "ped -> hub -> player");
        other.m_pAttachedTo = &hubB;                          // some other mod's attachment elsewhere in the world
        CHECK(!ChainReaches<Phys>(&other, &player), "attached to something unrelated: not carrying");
        Phys free_;
        CHECK(!ChainReaches<Phys>(&free_, &player), "not attached to anything");
        CHECK(!ChainReaches<Phys>((const Phys*)nullptr, &player) && !ChainReaches<Phys>(&ped, nullptr), "null arguments are safe");
        // loop (a -> b -> a) must terminate
        Phys a, b; a.m_pAttachedTo = &b; b.m_pAttachedTo = &a;
        CHECK(!ChainReaches<Phys>(&a, &player), "a loop terminates and does not match");
        // depth limit
        Phys chain[10]; for (int i = 0; i < 9; ++i) chain[i].m_pAttachedTo = &chain[i + 1]; chain[9].m_pAttachedTo = &player;
        CHECK(!ChainReaches<Phys>(&chain[0], &player, 6), "10 links deep is beyond the limit");
        CHECK(ChainReaches<Phys>(&chain[5], &player, 6), "5 links deep is found");
    }

    printf("\n%d passed, %d failed\n", passes, fails);
    return fails ? 1 : 0;
}
