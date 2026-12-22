// =============================================================================
// mm_carry.h  --  MotionMatching v15.3.4: "something is grabbed / carried -> the body does not lean, tilt or lag"
// =============================================================================
// SDK-free (.tools/test_carry.cpp exercises it offline).
//
// WHY: every posture effect of this plugin (speed / acceleration lean, roll / pitch, sprint crouch, feet lean, A / D steering, the mouse-driven
// yaw of hips / torso / head, slope lean, and the whole-body display-yaw lag of turn-in-place / moving turns) is applied to the SKELETON matrices
// at render time. A ped that another mod grabs (hold task, or attached to the player / to a rig on the player) is placed from the entity matrix or
// from the hand bone as the ENGINE sees them, never from what this plugin does to the skeleton afterwards. AttachSync tries to reproduce the
// change (MM_GetPoseDelta), but at SpeedLeanDeg 22 + MaxPitchDeg 12 + MaxRollDeg 20 + display yaw the hand moves by 0.2 - 0.3 m and any
// error of that estimate shows as the grabbed ped drifting forward while sprinting and swinging sideways when A / D or the mouse turns the body.
// The fix that cannot be wrong: while something is grabbed, those channels fade out, so the skeleton the engine used and the skeleton that is
// drawn are the same and there is nothing left to mis-estimate.
//
// Carry state = "a ped / vehicle is attached to the player" seen by this plugin itself (ChainReaches over the ped pool) OR reported by AttachSync
// through the export MM_SetCarry (it also knows about the hold-task case: ped attached to an object that sits in CJ's hand).
// =============================================================================
#pragma once
#include <math.h>

namespace mmcarry {

struct Config {
    int   enabled      = 1;       // [Carry] Enabled
    float leanScale    = 0.0f;    // [Carry] LeanScale   : share of BodyLean (all channels) that is kept while carrying. 0 = none, 1 = unchanged
    int   keepTurnLag  = 0;       // [Carry] KeepTurnLag : 1 = the display-yaw lag / turn-in-place stay on while carrying (0 = model follows the heading at once)
    float fadeTime     = 0.15f;   // [Carry] FadeTime    : s to fade the lean out / back in
    float releaseDelay = 0.35f;   // [Carry] ReleaseDelay: s the carry state outlasts the last "something is grabbed" sample (a mod that re-attaches for a frame cannot flicker it)
};

inline float Clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

class Carry {
public:
    Config cfg;
    bool   active = false;     // carrying (including the release delay)
    float  weight = 0.0f;      // 0..1 linear fade of the carry mode (1 = fully in)
    bool   edge   = false;     // `active` changed in the last Update

    // `carrying` = a grabbed ped / vehicle is on the player right now. Called once per game tick.
    void Update(bool carrying, float dt) {
        if (!(dt > 0.0f)) dt = 0.0f;
        if (dt > 0.1f) dt = 0.1f;                                   // a long frame (loading, pause) must not jump the fade
        if (!cfg.enabled) carrying = false;
        if (carrying) hold = cfg.releaseDelay;
        else if (hold > 0.0f) hold -= dt;
        const bool act = carrying || hold > 0.0f;
        edge = (act != active);
        active = act;
        const float target = active ? 1.0f : 0.0f;
        if (cfg.fadeTime <= 0.001f) weight = target;
        else {
            const float step = dt / cfg.fadeTime;
            if (weight < target) { weight += step; if (weight > target) weight = target; }
            else if (weight > target) { weight -= step; if (weight < target) weight = target; }
        }
    }

    // Multiplier for every BodyLean channel (1 = untouched, leanScale = fully carrying). Smoothstep: no kink at either end of the fade.
    float LeanFactor() const {
        const float w = Clamp01(weight), s = w * w * (3.0f - 2.0f * w);
        return 1.0f - s * (1.0f - Clamp01(cfg.leanScale));
    }
    // Display-yaw lag (turn in place / moving turn) and turn-in-place clips: off from the moment the carry state starts.
    bool SuppressTurnLag() const { return active && !cfg.keepTurnLag; }

    void Reset() { active = false; weight = 0.0f; hold = 0.0f; edge = false; }
private:
    float hold = 0.0f;
};

// A request from another plugin (MM_SetCarry) is only trusted while it is fresh: if AttachSync stops calling (unloaded, crashed, switched off)
// the carry mode ends by itself. Unsigned subtraction: safe across the GetTickCount() wrap.
inline bool Fresh(unsigned nowMs, unsigned stampMs, unsigned staleMs) { return (unsigned)(nowMs - stampMs) <= staleMs; }

// true when `e` hangs (directly or through a chain of attached entities, at most maxDepth links) on `target`.
// Phys is the game's CPhysical (only `m_pAttachedTo` is used); templated so the offline test can use a mock.
template <class Phys> inline bool ChainReaches(const Phys* e, const void* target, int maxDepth = 6) {
    if (!e || !target) return false;
    const void* cur = (const void*)e->m_pAttachedTo;
    for (int d = 0; cur && d < maxDepth; ++d) {
        if (cur == target) return true;
        cur = (const void*)((const Phys*)cur)->m_pAttachedTo;
    }
    return false;
}

}   // namespace mmcarry
