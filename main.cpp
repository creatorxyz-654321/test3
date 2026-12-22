// =============================================================================
//  MotionMatching.asi  --  v5: Stages 1, 2, 3, 3b (foot IK) and 4 (database runtime)
//  GTA San Andreas PC 1.0 US (x86), DK22Pac Plugin-SDK
//
//  v15.3: the foot IK is mm_footik.h, a native port of ozz-animation foot_ik (two-bone IK + aim IK + Thales ankle target + pelvis offset)
//  v5 ADDITIONS (all inside #ifdef MM_PEDMATH so the build can fall back to v4 if the
//  SDK member names used there do not match):
//    * STAGE 3b  Ground-adaptive leg IK: feet follow slopes/stairs, pelvis drops to let the
//                lower foot reach, two-bone IK about the knee. [FootIK] Enabled in the INI. Self-disables on faults.
//    * STAGE 4   Runtime half of real motion matching: loads MotionMatching.mmdb (built by
//                tools/ifp_to_mmdb.py from IFP clips), builds a trajectory query from CJ's motion
//                and finds the best clip/frame. SHADOW MODE: it logs what it would play; it does
//                not play anything yet because vanilla SA has no clips to switch to and loading
//                new IFP blocks needs verified CAnimManager signatures.
//
//  ---- original v1-v4 notes follow ----
//  STAGE 1: "Smooth Locomotion Blending + Diagnostics"
//
//  WHAT THIS IS (honest description):
//    * It is NOT motion matching. There is no pose database and no pose search.
//      Vanilla SA has no strafe / backward / turn-in-place clips to search over.
//    * It lengthens the cross-fades between looping full-body animations of the
//      player (idle <-> walk <-> run <-> sprint) by capping the blend rate
//      (CAnimBlendAssociation::m_fBlendDelta). Instant blends (scripted / combat
//      snaps) are left alone.
//    * STAGE 2 - MOMENTUM: learns which looping animations are locomotion (full-blend
//      while CJ is actually moving) and ramps their playback speed while they fade in
//      (acceleration) and fade out (braking). SA derives on-foot movement from the
//      animation, so playback speed changes real movement speed. Open-loop, no
//      feedback from measured speed.
//    * NOT included yet (needs a verified render/anim hook): body lean, foot locking/IK,
//      pose database / real motion matching.
//    * It contains a diagnostics dumper (default key F9) that writes every
//      animation association of the player to MotionMatching.log. That data is
//      what the later stages (speed matching, lean, foot lock) are built on.
//
//  SAFETY DESIGN:
//    * Only SDK members confirmed in CAnimBlendAssociation.h are used
//      (m_fBlendAmount, m_fBlendDelta, m_fCurrentTime, m_fSpeed, m_nAnimId,
//       m_nAnimGroup, m_nFlags / bitfields).
//    * The player's association list is found through the clump's anim-data
//      plugin slot (game global ClumpOffset @ 0xB5F878, 1.0 US). Every node is
//      validated against the CAnimBlendAssociation vtable (0x85C6D0, from the
//      SDK's VTABLE_DESC) and every memory read is SEH-guarded. If validation
//      fails persistently, or faults repeat, the plugin disables itself and
//      logs why instead of crashing the game.
// =============================================================================

#ifndef GTAGAME_NAME
#define GTAGAME_NAME "San Andreas"
#endif
#ifndef GTAGAME_ABBR
#define GTAGAME_ABBR "SA"
#endif
#ifndef GTAGAME_ABBRLOW
#define GTAGAME_ABBRLOW "sa"
#endif
#ifndef GTAGAME_PROTAGONISTNAME
#define GTAGAME_PROTAGONISTNAME "CJ"
#endif
#ifndef GTAGAME_CITYNAME
#define GTAGAME_CITYNAME "San Andreas"
#endif

#include <windows.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <cstdint>
#include <cmath>

#include "plugin.h"
#include "game_sa/common.h"
#include "game_sa/CPlayerPed.h"
#include "game_sa/CAnimManager.h"
#include "game_sa/CAnimBlendAssociation.h"
#ifdef MM_PEDMATH
#include "game_sa/CWorld.h"
#endif
#ifdef MM_CORPSE
#include "game_sa/CPools.h"   // v14: dead-body sensing (iterates the ped pool)
#endif
#include "mm_database.h"
#include "mm_legmatch.h"   // SDK-free maths: lean / steering / turn-in-place / corpses (unit-tested offline)
#include "mm_footik.h"     // v15.3: foot IK = native port of ozz-animation foot_ik (SDK-free, unit-tested offline)
#include "mm_animblock.h"  // v15.3: [AnimDisable] listed animations switch BodyLean + WASD movement off (SDK-free, unit-tested offline)
#include "mm_carry.h"      // v15.3.4: [Carry] a grabbed / carried ped or vehicle fades BodyLean + the turn lag out (SDK-free, unit-tested offline)
#ifdef MM_SAFETYHOOK
#include "mm_hooks.h"   // v11: SafetyHook + Zydis observer hook on CAnimManager::BlendAnimation
#endif

using namespace plugin;

// ----------------------------------------------------------------------------
// Constants (GTA SA 1.0 US)
// ----------------------------------------------------------------------------
static const uintptr_t ADDR_CLUMP_OFFSET   = 0xB5F878; // anim-data plugin offset inside RpClump
static const uintptr_t ADDR_ASSOC_VTABLE   = 0x85C6D0; // CAnimBlendAssociation vtable (SDK VTABLE_DESC)
static const int       MAX_ASSOCS          = 32;

// ----------------------------------------------------------------------------
// Settings
// ----------------------------------------------------------------------------
struct Settings {
    int   enabled;
    float maxBlendRate;        // max |blend delta| (1/sec) for looping full-body anims
    float instantThreshold;    // |delta| >= this is treated as an intentional snap
    float maxVerticalSpeed;    // skip when falling / jumping faster than this
    int   debug;               // write periodic log lines
    int   dumpKey;             // virtual-key code for one-shot dump (0 = off)
    int   logIntervalFrames;   // periodic log interval when debug=1
    int   captureKey;          // virtual-key: toggles CSV capture (0 = off)
    int   captureInterval;     // frames between capture rows
    int   momentumEnabled;     // stage 2 on/off
    float startScale;          // playback-speed scale of a locomotion clip at blend 0 while fading IN
    float stopScale;           // playback-speed scale at blend 0 while fading OUT
    float learnMinSpeed;       // horizontal speed above which the dominant clip is learned as locomotion
    float blendSmoothTime;     // seconds; low-pass time constant for walk/run/sprint blend weights (0 = off)
    int   leanEnabled;         // stage 3 (experimental) body lean; also toggled at runtime
    int   leanToggleKey;       // virtual-key: toggle lean on/off
    int   leanTestKey;         // virtual-key: toggle exaggerated roll test
    float maxRollDeg;
    float maxPitchDeg;
    float rollPerAccel;        // degrees of roll per m/s^2 of lateral acceleration
    float pitchPerAccel;       // degrees of pitch per m/s^2 of longitudinal acceleration
    float rollSign;            // +1 / -1 to flip direction
    float pitchSign;
    float leanSmoothTime;      // seconds
    float torsoLead;           // seconds: torso yaw = turn rate * this
    float headLead;            // seconds: head yaw = turn rate * this
    float maxTorsoYawDeg;
    float maxHeadYawDeg;
    float yawSign;             // +1 / -1 to flip direction
};

static Settings g = { 1, 2.5f, 50.0f, 0.04f, 0, 0x78, 120, 0x79, 5, 1, 0.8f, 0.65f, 0.015f, 0.12f, 0, 0x76, 0x75, 12.0f, 8.0f, 0.8f, 1.0f, 1.0f, 1.0f, 0.1f, 0.12f, 0.25f, 15.0f, 35.0f, 1.0f };

// v5 settings (kept apart from Settings so the positional initialiser above is untouched)
struct Settings2 {
    int   footEnabled;       // [FootIK] Enabled
    int   mmEnabled;         // stage 4 runtime on/off
    char  mmPath[MAX_PATH];  // database file
    int   mmInterval;        // query every N frames
    float mmPenalty;         // switch penalty (normalised units)
    float mmSpeedScale;      // m_vecMoveSpeed (units/frame) -> m/s
};
static Settings2 g2 = { 1, 1, { 0 }, 6, 0.3f, 50.0f };
// v6 settings: smoother head / torso, speed-based forward lean (gif look)
struct Settings3 {
    float headSmooth, torsoSmooth;        // seconds, low-pass of head / torso yaw
    float headMaxRate, torsoMaxRate;      // deg/s hard limit on yaw speed
    float turnDeadzone;                   // rad/s of turn rate ignored (noise)
    float speedLeanDeg, speedLeanRef;     // forward lean at sprint (deg), speed (m/s) at which it is reached
};
static Settings3 g3 = { 0.30f, 0.20f, 60.0f, 50.0f, 0.35f, 8.0f, 11.0f };
// v8: transient clip playback from ped.ifp (experimental, OFF by default)
struct Settings4 { int enabled, toggleKey, useStart, useStop, useTurn; float maxWeight, fadeIn, fadeOut, cooldown; };
static Settings4 g4 = { 0, 0x7A, 0, 0, 1, 0.8f, 0.08f, 0.20f, 0.6f };
// v14 feet-driven posture (kept apart from Settings so the positional initialisers stay untouched)
struct Settings7 { int feetLean; float share, maxFeetDeg, pivot, hipLead, maxHipDeg, hipSmooth, sprintDrop, headUp, maxHeadPitch; int swingGuard; float swingTilt; };
static Settings7 g7 = { 1, 0.55f, 11.0f, 0.30f, 0.07f, 16.0f, 0.10f, 0.05f, 0.45f, 18.0f, 1, 0.60f };
// v15: A / D steering intent (head -> torso -> hips lead, banking, model trails the heading while moving) + slope lean (see mm_legmatch.h mmleg::steer / SlopeLean)
struct Settings8 { int steer, keyL, keyR, moving; float movingSmooth; mmleg::steer::Cfg c; int slope; float slopeUp, slopeDown, slopeRoll, slopeMax; };
static Settings8 g8 = { 1, 0x41, 0x44, 1, 0.10f, mmleg::steer::Cfg(), 1, 0.50f, 0.30f, 0.35f, 18.0f };
static float g_steerAxis = 0.0f;       // smoothed A/D axis, +1 = left
static float g_slopePitchDeg = 0.0f, g_slopeRollDeg = 0.0f;
// v15.2: switches for every feature added in v15.2 (INI only; there are no in-game toggle keys any more) + their tunables
struct Settings9 {
    int   gradualTurn;     // [TurnInPlace] GradualTurn: continuous turn model (no snap while a key is held)   0 = v15 hard-switch rules
    int   vehicleFix;      // [TurnInPlace] VehicleFix : a stale ped->m_pVehicle no longer counts as "in a vehicle" after getting out
    int   airMM;           // [Airborne]    Enabled    : motion matching (query, momentum, lean, steering, moving turn) keeps running in the air
    int   aimIdle;         // [Aiming]      IdleAim    : standing still and aiming: legs / hips pivot, the upper body stays on the aim
    float aimMaxLag;       // [Aiming]      MaxLagDeg
    float aimSmooth;       // [Aiming]      SmoothTime
    float limitRate;       // [TurnInPlace] LagLimitRate (deg/s)
    float speedSmooth;     // [TurnInPlace] SpeedSmoothTime (s)
    float clipMaxOmega;    // [TurnClips]   MaxHeadingRateDeg: no database turn clip is started while the heading still turns faster than this
    int   airSpeedLean;    // [Airborne]    SpeedLean   : speed / acceleration lean (SpeedLeanDeg, roll / pitch from W/S/A/D movement, sprint drop) in the air (default 0 = off)
    int   airSteerKeys;    // [Airborne]    SteerKeys   : A / D key steering (head -> torso -> hips lead, banking) in the air (default 0 = off)
};
static Settings9 g9 = { 1, 1, 1, 1, 45.0f, 0.18f, 160.0f, 0.12f, 45.0f, 0, 0 };
static mmleg::tip::Cfg   g_tipCfg;
static mmleg::tip::State g_tipState;
static float g_visAim = 0.0f;          // 0..1 smoothed "aiming standing still" weight (upper body lead -> 1, foot pivot -> 0)
static float g_visOmegaDeg = 0.0f;     // smoothed heading rate (deg/s)
static bool  g_airReal = false;        // true vertical speed above [Blending] MaxVerticalSpeed (jump / fall), regardless of [Airborne]
// v15.3: is the ped's feet-on-ground flag known / set? Resolved at compile time like MmInVehFlag. -1 = this SDK has no such flag.
template <class P> static int MmStandingFlag(P* p) {
    (void)p;
    if constexpr (requires { p->bIsStanding; })                    return p->bIsStanding ? 1 : 0;
    else if constexpr (requires { p->m_nPedFlags.bIsStanding; })   return p->m_nPedFlags.bIsStanding ? 1 : 0;
    else if constexpr (requires { p->m_nFlags.bIsStanding; })      return p->m_nFlags.bIsStanding ? 1 : 0;
    else if constexpr (requires { p->m_bIsStanding; })             return p->m_bIsStanding ? 1 : 0;
    else return -1;
}
static float g_airHold = 0.0f;   // v15.3: seconds the "in the air" verdict is kept after the last airborne frame (slow falls, jump apex, hovering)
static bool  g_tcRotUseless = false;   // turn clips: verdict "the clip does not rotate the skeleton" (reset when a new vehicle trip starts)
static int   g_tcUselessFrames = 0;
static bool  g_vehAnim = false;        // a car / bike / boat / heli animation of the player is playing (entering, seated, leaving)
static bool GameWindowFocused();
static bool MmSlopeProbe(CPlayerPed* ped, float* zAhead, float* zBehind, float* zRight, float* zLeft);
static float g_hipYawDeg = 0.0f, g_sprintDrop = 0.0f;   // smoothed posture channels (set in UpdateLean)
static bool  g_postBroken = false; static int g_postFails = 0;
static mmab::Blocker    g_ab;            // v15.3 [AnimDisable]: listed animations switch BodyLean + WASD movement off
static int               g_abBad = 0;     // INI tokens of [AnimDisable] that were not understood (logged at start-up)
static mmcarry::Carry    g_carry;         // v15.3.4 [Carry]: something is grabbed / carried -> BodyLean + the display-yaw lag fade out (see mm_carry.h)
static volatile int      g_carryExt = 0;          // v15.3.4: last MM_SetCarry(state) from AttachSync (grabbed ped / vehicle on a hold task or on a rig attached to the player)
static volatile unsigned g_carryExtStamp = 0;     // GetTickCount() of that call; a request older than ~0.3 s is ignored (AttachSync stopped calling = carry ends)
static bool              g_carryOwn = false;      // v15.3.4: own scan result: a ped is attached (directly or through a chain) to the player
static int               g_carryLogged = 0;       // v15.3.4: number of carry on / off edges written to the log (capped)
static mmik::FootIK      g_ik;            // v15.3: the foot IK (ozz-animation foot_ik port), configured from [FootIK] in LoadSettings
static mmik::LegSnap     g_legSnap;       // v14.2: the freshly animated legs of this frame (swing-leg guard)
static unsigned          g_legSnapFrame = 0xFFFFFFFFu;
static int               g_guardLogged = 0;
static float             g_fkPoseSig[48]; static bool g_fkPoseSigValid = false;   // pelvis + both ankles after the whole render chain: a pose drawn twice is processed once
static int   g_actionGate = 1;     // v13: IK off during jump / climb / fall / get-up animations (+ hold-off after them)
static float g_actionHold = 0.35f; // s
// v9: turn-in-place (visual pivot smoothing)
struct Settings5 { int enabled; float smooth, maxRate, maxAngle, maxSpeed, lead; };
static Settings5 g5 = { 1, 0.14f, 540.0f, 360.0f, 1.5f, 0.5f };
// v11: turn clips chosen by a real database query (see mm_database.h QueryTurn) + foot pivot
struct Settings6 { int enabled; float tolDeg, minAngleDeg, weight, fadeOut, pivot; int allowReverse, spinKey, hookEnabled; char block[32]; };
static Settings6 g6 = { 1, 30.0f, 60.0f, 1.0f, 0.15f, 0.35f, 0, 0x7B, 1, "ped" };
static bool  g_tcActive = false;       // a turn clip is playing
static float g_tcRot    = 0.0f;        // MEASURED yaw (deg, CCW +) that the clip currently adds to CJ's pelvis
static float g_tcRate   = 0.0f;        // deg/s at which the visual lag unwinds while the clip plays
static bool  g_aiming = false;      // mouse buttons held (aim / shoot / fight) or released < 0.5 s ago
static float g_aimLatch = 0.0f;
static float g_visYaw = 0.0f;          // degrees; visual model yaw lag (CCW +), applied in the render hook
static bool g_pedMathCompiled = false;   // set by the plugin constructor when MM_PEDMATH is compiled in

static char g_iniPath[MAX_PATH];
static char g_logPath[MAX_PATH];
static char g_capPath[MAX_PATH];
static bool g_capturing = false;

static int      g_faults        = 0;
static int      g_noListFrames  = 0;
static bool     g_disabledLogged = false;
static unsigned g_frame         = 0;
static mmleg::CorpseCfg g_cc;           // v15.3.2: dead-body model settings ([Corpse] in the INI)

// performance counters
static LARGE_INTEGER g_qpf;
static double        g_costAccumUs = 0.0;
static unsigned      g_costSamples = 0;
static double        g_costMaxUs   = 0.0;
static unsigned      g_clampedTotal = 0;

// ----------------------------------------------------------------------------
// Logging / INI
// ----------------------------------------------------------------------------
static void Log(const char* fmt, ...) {
    FILE* f = fopen(g_logPath, "a");
    if (!f) return;
    fprintf(f, "[%8lu] ", (unsigned long)GetTickCount());
    va_list ap;
    va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

static void ResolvePaths() {
    HMODULE h = nullptr;
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                       (LPCSTR)&ResolvePaths, &h);
    char path[MAX_PATH] = { 0 };
    GetModuleFileNameA(h, path, MAX_PATH);
    char* slash = strrchr(path, '\\');
    if (slash) *(slash + 1) = 0;
    _snprintf(g_iniPath, MAX_PATH, "%sMotionMatching.ini", path);
    _snprintf(g_logPath, MAX_PATH, "%sMotionMatching.log", path);
    _snprintf(g_capPath, MAX_PATH, "%sMotionMatching_capture.csv", path);
    g_capPath[MAX_PATH - 1] = 0;
    g_iniPath[MAX_PATH - 1] = 0;
    g_logPath[MAX_PATH - 1] = 0;
}

static float IniFloat(const char* sec, const char* key, float def) {
    char d[64], b[64];
    _snprintf(d, sizeof d, "%f", def);
    GetPrivateProfileStringA(sec, key, d, b, sizeof b, g_iniPath);
    return (float)atof(b);
}

static int IniInt(const char* sec, const char* key, int def) {
    char d[64], b[64];
    _snprintf(d, sizeof d, "%d", def);
    GetPrivateProfileStringA(sec, key, d, b, sizeof b, g_iniPath);
    return (int)strtol(b, nullptr, 0); // base 0: accepts decimal and 0x.. hex
}

static void LoadSettings() {
    g.enabled           = IniInt  ("General",  "Enabled",           1);
    g.maxBlendRate      = IniFloat("Blending", "MaxBlendRate",      2.5f);
    g.instantThreshold  = IniFloat("Blending", "InstantThreshold",  50.0f);
    g.maxVerticalSpeed  = IniFloat("Blending", "MaxVerticalSpeed",  0.04f);
    g.debug             = IniInt  ("Debug",    "Enabled",           0);
    g.dumpKey           = IniInt  ("Debug",    "DumpKey",           0x78);
    g.logIntervalFrames = IniInt  ("Debug",    "LogIntervalFrames", 120);
    g.captureKey        = IniInt  ("Debug",    "CaptureKey",        0x79);
    g.captureInterval   = IniInt  ("Debug",    "CaptureIntervalFrames", 5);
    if (g.captureInterval < 1) g.captureInterval = 1;
    g.momentumEnabled   = IniInt  ("Momentum", "Enabled",           1);
    g.startScale        = IniFloat("Momentum", "StartSpeedScale",   0.8f);
    g.stopScale         = IniFloat("Momentum", "StopSpeedScale",    0.65f);
    g.learnMinSpeed     = IniFloat("Momentum", "LearnMinSpeed",     0.015f);
    if (g.startScale < 0.3f) g.startScale = 0.3f;
    if (g.startScale > 1.0f) g.startScale = 1.0f;
    if (g.stopScale  < 0.3f) g.stopScale  = 0.3f;
    if (g.stopScale  > 1.0f) g.stopScale  = 1.0f;
    if (g.learnMinSpeed < 0.001f) g.learnMinSpeed = 0.001f;
    g.blendSmoothTime   = IniFloat("Momentum", "LocomotionBlendSmoothTime", 0.12f);
    if (g.blendSmoothTime < 0.0f) g.blendSmoothTime = 0.0f;
    if (g.blendSmoothTime > 0.6f) g.blendSmoothTime = 0.6f;
    g.leanEnabled   = IniInt  ("BodyLean", "Enabled",        0);
    g.leanToggleKey = 0;   // v15.2: no in-game toggle / test keys any more (INI switches only); only [Debug] DumpKey (F9) and CaptureKey (F10) remain
    g.leanTestKey   = 0;
    g.maxRollDeg    = IniFloat("BodyLean", "MaxRollDeg",     12.0f);
    g.maxPitchDeg   = IniFloat("BodyLean", "MaxPitchDeg",    8.0f);
    g.rollPerAccel  = IniFloat("BodyLean", "RollPerAccel",   0.8f);
    g.pitchPerAccel = IniFloat("BodyLean", "PitchPerAccel",  1.0f);
    g.rollSign      = IniFloat("BodyLean", "RollSign",       1.0f);
    g.pitchSign     = IniFloat("BodyLean", "PitchSign",      1.0f);
    g.leanSmoothTime= IniFloat("BodyLean", "SmoothTime",     0.1f);
    if (g.maxRollDeg  < 0.0f) g.maxRollDeg  = 0.0f;
    if (g.maxRollDeg  > 30.0f) g.maxRollDeg = 30.0f;
    if (g.maxPitchDeg < 0.0f) g.maxPitchDeg = 0.0f;
    if (g.maxPitchDeg > 20.0f) g.maxPitchDeg = 20.0f;
    if (g.leanSmoothTime < 0.01f) g.leanSmoothTime = 0.01f;
    g.torsoLead     = IniFloat("BodyLean", "TorsoYawLead",    0.12f);
    g.headLead      = IniFloat("BodyLean", "HeadYawLead",     0.25f);
    g.maxTorsoYawDeg= IniFloat("BodyLean", "MaxTorsoYawDeg",  15.0f);
    g.maxHeadYawDeg = IniFloat("BodyLean", "MaxHeadYawDeg",   35.0f);
    g.yawSign       = IniFloat("BodyLean", "YawSign",         1.0f);
    if (g.maxTorsoYawDeg < 0.0f) g.maxTorsoYawDeg = 0.0f;
    if (g.maxTorsoYawDeg > 40.0f) g.maxTorsoYawDeg = 40.0f;
    if (g.maxHeadYawDeg  < 0.0f) g.maxHeadYawDeg  = 0.0f;
    if (g.maxHeadYawDeg  > 60.0f) g.maxHeadYawDeg = 60.0f;

    g7.feetLean     = IniInt  ("BodyLean", "FeetLean",        1);
    g7.share        = IniFloat("BodyLean", "FeetLeanShare",   0.55f);
    g7.maxFeetDeg   = IniFloat("BodyLean", "FeetLeanMaxDeg",  11.0f);
    g7.pivot        = IniFloat("BodyLean", "FeetPivotHeight", 0.30f);
    g7.hipLead      = IniFloat("BodyLean", "HipYawLead",      0.07f);
    g7.maxHipDeg    = IniFloat("BodyLean", "MaxHipYawDeg",    16.0f);
    g7.hipSmooth    = IniFloat("BodyLean", "HipSmoothTime",   0.10f);
    g7.sprintDrop   = IniFloat("BodyLean", "SprintDrop",      0.05f);
    g7.headUp       = IniFloat("BodyLean", "HeadPitchComp",   0.45f);
    g7.maxHeadPitch = IniFloat("BodyLean", "MaxHeadPitchDeg", 18.0f);
    g7.swingGuard   = IniInt  ("FootIK",   "SwingGuard",      1);
    g7.swingTilt    = IniFloat("BodyLean", "SwingLegTilt",    0.60f);
    if (g7.swingTilt < 0.0f) g7.swingTilt = 0.0f;
    if (g7.swingTilt > 1.0f) g7.swingTilt = 1.0f;
    g8.steer        = IniInt  ("Steer", "Enabled",          1);
    g8.keyL         = IniInt  ("Steer", "KeyLeft",          0x41);   // A
    g8.keyR         = IniInt  ("Steer", "KeyRight",         0x44);   // D
    g8.c.headDeg    = IniFloat("Steer", "HeadLeadDeg",      16.0f);
    g8.c.torsoDeg   = IniFloat("Steer", "TorsoLeadDeg",     9.0f);
    g8.c.hipDeg     = IniFloat("Steer", "HipLeadDeg",       6.0f);
    g8.c.bankDeg    = IniFloat("Steer", "BankDeg",          9.0f);
    g8.c.attack     = IniFloat("Steer", "AttackTime",       0.07f);
    g8.c.release    = IniFloat("Steer", "ReleaseTime",      0.14f);
    g8.moving       = IniInt  ("Steer", "MovingTurn",       1);
    g8.c.movingLagDeg = IniFloat("Steer", "MovingLagDeg",   18.0f);
    g8.movingSmooth = IniFloat("Steer", "MovingSmoothTime", 0.10f);
    g8.slope        = IniInt  ("SlopeLean", "Enabled",      1);
    g8.slopeUp      = IniFloat("SlopeLean", "UphillShare",  0.50f);
    g8.slopeDown    = IniFloat("SlopeLean", "DownhillShare",0.30f);
    g8.slopeRoll    = IniFloat("SlopeLean", "SideShare",    0.35f);
    g8.slopeMax     = IniFloat("SlopeLean", "MaxDeg",       18.0f);
    if (g8.c.movingLagDeg < 0.0f) g8.c.movingLagDeg = 0.0f;
    if (g8.c.movingLagDeg > 45.0f) g8.c.movingLagDeg = 45.0f;
    if (g8.movingSmooth < 0.04f) g8.movingSmooth = 0.04f;
    if (g8.c.attack < 0.02f) g8.c.attack = 0.02f;
    if (g8.c.release < 0.02f) g8.c.release = 0.02f;
    if (g8.slopeMax < 0.0f) g8.slopeMax = 0.0f;
    if (g8.slopeMax > 25.0f) g8.slopeMax = 25.0f;
    if (g7.share < 0.0f) g7.share = 0.0f;
    if (g7.share > 1.0f) g7.share = 1.0f;
    if (g7.maxFeetDeg < 0.0f) g7.maxFeetDeg = 0.0f;
    if (g7.maxFeetDeg > 20.0f) g7.maxFeetDeg = 20.0f;
    if (g7.pivot < 0.0f) g7.pivot = 0.0f;
    if (g7.pivot > 0.7f) g7.pivot = 0.7f;
    if (g7.maxHipDeg < 0.0f) g7.maxHipDeg = 0.0f;
    if (g7.maxHipDeg > 35.0f) g7.maxHipDeg = 35.0f;
    if (g7.hipSmooth < 0.02f) g7.hipSmooth = 0.02f;
    if (g7.sprintDrop < 0.0f) g7.sprintDrop = 0.0f;
    if (g7.sprintDrop > 0.12f) g7.sprintDrop = 0.12f;
    if (g7.headUp < 0.0f) g7.headUp = 0.0f;
    if (g7.headUp > 1.0f) g7.headUp = 1.0f;
    g2.footEnabled   = IniInt  ("FootIK", "Enabled",        1);
    {   // v15.3.2: dead-body model
        g_cc.model      = IniInt  ("Corpse", "Model",          2);
        g_cc.chestHW    = IniFloat("Corpse", "ChestHalfWidth", 0.19f);
        g_cc.chestHD    = IniFloat("Corpse", "ChestHalfDepth", 0.115f);
        g_cc.waistHW    = IniFloat("Corpse", "WaistHalfWidth", 0.16f);
        g_cc.waistHD    = IniFloat("Corpse", "WaistHalfDepth", 0.10f);
        g_cc.pelvisHW   = IniFloat("Corpse", "PelvisHalfWidth",0.17f);
        g_cc.pelvisHD   = IniFloat("Corpse", "PelvisHalfDepth",0.11f);
        g_cc.limbScale  = IniFloat("Corpse", "LimbScale",      1.0f);
        g_cc.headR      = IniFloat("Corpse", "HeadRadius",     0.105f);
        g_cc.lift       = IniFloat("Corpse", "Lift",           0.0f);
        g_cc.footprint  = IniFloat("Corpse", "Footprint",      0.04f);
        g_cc.bodyScale  = IniFloat("Corpse", "BodyThickness",  0.85f);     // v15.3.3: scales every body thickness (new key: old INI values of the other keys keep working)
        g_cc.softSink   = IniFloat("Corpse", "SoftSink",       0.045f);    // v15.3.3: m a foot sinks into a dead body
        g_cc.anchor     = IniInt  ("Corpse", "AnchorToGround", 1);
        g_cc.anchorUp   = IniFloat("Corpse", "AnchorUp",       0.05f);
        g_cc.anchorDown = IniFloat("Corpse", "AnchorDown",     0.10f);
        if (g_cc.limbScale < 0.5f) g_cc.limbScale = 0.5f;
        if (g_cc.limbScale > 2.0f) g_cc.limbScale = 2.0f;
        if (g_cc.footprint < 0.0f) g_cc.footprint = 0.0f;
        if (g_cc.footprint > 0.12f) g_cc.footprint = 0.12f;
        if (g_cc.lift < -0.2f) g_cc.lift = -0.2f;
        if (g_cc.lift > 0.2f) g_cc.lift = 0.2f;
    }
    g2.mmEnabled     = IniInt  ("Stage4", "Enabled",        1);
    g2.mmInterval    = IniInt  ("Stage4", "QueryIntervalFrames", 6);
    g2.mmPenalty     = IniFloat("Stage4", "SwitchPenalty",  0.3f);
    g2.mmSpeedScale  = IniFloat("Stage4", "SpeedScale",     50.0f);
    if (g2.mmInterval < 1) g2.mmInterval = 1;
    g5.enabled  = IniInt  ("TurnInPlace", "Enabled",      1);
    g9.gradualTurn = IniInt  ("TurnInPlace", "GradualTurn",   1);   // v15.2: no snap while A / D is held (0 = v15 rules)
    g9.vehicleFix  = IniInt  ("TurnInPlace", "VehicleFix",    1);   // v15.2: works again after getting out of a vehicle (0 = v15 pointer test)
    g9.limitRate   = IniFloat("TurnInPlace", "LagLimitRate",  160.0f);
    g9.speedSmooth = IniFloat("TurnInPlace", "SpeedSmoothTime", 0.12f);
    g9.airMM       = IniInt  ("Airborne",    "Enabled",       1);   // v15.2: motion matching also while jumping / falling
    g9.airSpeedLean = IniInt ("Airborne",    "SpeedLean",     0);   // speed / acceleration lean in the air (0 = off)
    g9.airSteerKeys = IniInt ("Airborne",    "SteerKeys",     0);   // A / D key steering in the air (0 = off)
    g9.aimIdle     = IniInt  ("Aiming",      "IdleAim",       1);   // v15.2: standing still and aiming
    g9.aimMaxLag   = IniFloat("Aiming",      "MaxLagDeg",     45.0f);
    g9.aimSmooth   = IniFloat("Aiming",      "SmoothTime",    0.18f);
    g9.clipMaxOmega = IniFloat("TurnClips",  "MaxHeadingRateDeg", 45.0f);
    if (g9.limitRate < 30.0f) g9.limitRate = 30.0f;
    if (g9.limitRate > 720.0f) g9.limitRate = 720.0f;
    if (g9.speedSmooth < 0.02f) g9.speedSmooth = 0.02f;
    if (g9.speedSmooth > 0.6f) g9.speedSmooth = 0.6f;
    if (g9.aimMaxLag < 0.0f) g9.aimMaxLag = 0.0f;
    if (g9.aimMaxLag > 90.0f) g9.aimMaxLag = 90.0f;
    if (g9.aimSmooth < 0.03f) g9.aimSmooth = 0.03f;
    if (g9.clipMaxOmega < 5.0f) g9.clipMaxOmega = 5.0f;
    g5.smooth   = IniFloat("TurnInPlace", "SmoothTime",   0.14f);
    g5.maxRate  = IniFloat("TurnInPlace", "MaxRateDeg",   540.0f);
    g5.maxAngle = IniFloat("TurnInPlace", "MaxAngleDeg",  360.0f);
    g5.lead     = IniFloat("TurnInPlace", "UpperBodyLead", 0.5f);
    g6.enabled      = IniInt  ("TurnClips", "Enabled",       1);
    g6.tolDeg       = IniFloat("TurnClips", "OvershootTolDeg", 30.0f);
    g6.minAngleDeg  = IniFloat("TurnClips", "MinAngleDeg",   60.0f);
    g6.weight       = IniFloat("TurnClips", "Weight",        1.0f);
    g6.fadeOut      = IniFloat("TurnClips", "FadeOut",       0.15f);
    g6.pivot        = IniFloat("TurnInPlace", "FootPivot",   0.35f);
    g6.allowReverse = IniInt  ("TurnClips", "AllowReverse",  0);
    g6.spinKey      = 0;
    g6.hookEnabled  = IniInt  ("Hooks", "Enabled",           1);
    GetPrivateProfileStringA("TurnClips", "AnimBlock", "ped", g6.block, sizeof(g6.block), g_iniPath);
    if (g6.pivot < 0.0f) g6.pivot = 0.0f;
    if (g6.pivot > 1.0f) g6.pivot = 1.0f;
    if (g6.weight < 0.2f) g6.weight = 0.2f;
    if (g6.weight > 1.0f) g6.weight = 1.0f;
    g5.maxSpeed = IniFloat("TurnInPlace", "MaxSpeed",     1.5f);
    if (g5.smooth < 0.03f) g5.smooth = 0.03f;
    if (g5.maxRate < 60.0f) g5.maxRate = 60.0f;
    if (g5.maxAngle > 360.0f) g5.maxAngle = 360.0f;   // v11: was 170 (the old hard cap)
    if (g5.maxAngle < 10.0f)  g5.maxAngle = 10.0f;
    g4.enabled   = IniInt  ("Playback", "Enabled",    0);
    g4.toggleKey = 0;
    g4.useStart  = IniInt  ("Playback", "UseWalkStart", 0);
    g4.useStop   = IniInt  ("Playback", "UseRunStop",   0);
    g4.useTurn   = IniInt  ("Playback", "UseTurnClips",  1);
    g4.maxWeight = IniFloat("Playback", "MaxWeight",  0.8f);
    g4.fadeIn    = IniFloat("Playback", "FadeIn",     0.08f);
    g4.fadeOut   = IniFloat("Playback", "FadeOut",    0.20f);
    g4.cooldown  = IniFloat("Playback", "Cooldown",   0.6f);
    if (g4.maxWeight < 0.1f) g4.maxWeight = 0.1f;
    if (g4.maxWeight > 1.0f) g4.maxWeight = 1.0f;
    if (g4.fadeIn  < 0.02f) g4.fadeIn  = 0.02f;
    if (g4.fadeOut < 0.02f) g4.fadeOut = 0.02f;
    g3.headSmooth       = IniFloat("BodyLean", "HeadSmoothTime",   0.15f);
    g3.torsoSmooth      = IniFloat("BodyLean", "TorsoSmoothTime",  0.20f);
    g3.headMaxRate      = IniFloat("BodyLean", "HeadMaxRateDeg",   140.0f);
    g3.torsoMaxRate     = IniFloat("BodyLean", "TorsoMaxRateDeg",  50.0f);
    g3.turnDeadzone     = IniFloat("BodyLean", "TurnDeadzone",     0.25f);
    g3.speedLeanDeg     = IniFloat("BodyLean", "SpeedLeanDeg",     8.0f);
    g3.speedLeanRef     = IniFloat("BodyLean", "SpeedLeanRefSpeed",11.0f);
    if (g3.headSmooth  < 0.02f) g3.headSmooth  = 0.02f;
    if (g3.torsoSmooth < 0.02f) g3.torsoSmooth = 0.02f;
    {   // v15.3: foot IK = ozz-animation foot_ik (the sample's own controls keep their names: PelvisCorrection, TwoBoneIK, AimIK, FootHeight, Weight, Soften)
        mmik::Config& c = g_ik.cfg;
        c.enabled          = g2.footEnabled;
        c.pelvisCorrection = IniInt  ("FootIK", "PelvisCorrection", 1);
        c.twoBone          = IniInt  ("FootIK", "TwoBoneIK",         1);
        c.aim              = IniInt  ("FootIK", "AimIK",             1);
        c.footHeight       = IniFloat("FootIK", "FootHeight",        0.0f);   // 0 = measured while CJ stands still on flat ground
        c.weight           = IniFloat("FootIK", "Weight",            1.0f);
        c.soften           = IniFloat("FootIK", "Soften",            1.0f);
        c.rayUp            = IniFloat("FootIK", "RayUp",             0.5f);
        c.rayDown          = IniFloat("FootIK", "RayDown",           1.1f);
        c.plantLo          = IniFloat("FootIK", "PlantClearLo",      0.05f);
        c.plantHi          = IniFloat("FootIK", "PlantClearHi",      0.22f);
        c.stepMaxUp        = IniFloat("FootIK", "StepMaxUp",         0.38f);
        c.softStepMaxUp    = IniFloat("FootIK", "SoftStepMaxUp",     0.52f);   // v15.3.2: same limit when the surface is a dead body
        c.softMinNormalZ   = IniFloat("FootIK", "SoftMinNormalZ",    0.20f);
        c.maxShift         = IniFloat("FootIK", "MaxOffset",         0.40f);
        c.tiltMaxDeg       = IniFloat("FootIK", "TiltMaxDeg",        40.0f);
        c.aimKeepAnim      = IniFloat("FootIK", "AimKeepAnimTilt",   1.0f);
        c.floorTol         = IniFloat("FootIK", "FloorTolerance",    0.010f);
        c.pelvisDropMax    = IniFloat("FootIK", "PelvisDropMax",     0.36f);
        c.pelvisRaiseMax   = IniFloat("FootIK", "PelvisRaiseMax",    0.22f);
        c.weightSmooth     = IniFloat("FootIK", "WeightSmoothTime",  0.06f);
        c.targetSmooth     = IniFloat("FootIK", "TargetSmoothTime",  0.06f);
        c.normalSmooth     = IniFloat("FootIK", "NormalSmoothTime",  0.06f);
        c.pelvisSmooth     = IniFloat("FootIK", "PelvisSmoothTime",  0.10f);
        c.pelvisDownSpeed  = IniFloat("FootIK", "PelvisDownSpeed",   2.5f);
        c.pelvisUpSpeed    = IniFloat("FootIK", "PelvisUpSpeed",     1.2f);
        c.lostDelay        = IniFloat("FootIK", "LostDelay",         0.15f);
        c.groundHold       = IniFloat("FootIK", "GroundHold",        0.30f);
        // v15.3.5: [FootIKBig] size profile for oversized skins (Hulk). Only active when the animated leg is >= MinScale x CJ's; below that nothing changes.
        c.bigEnabled       = IniInt  ("FootIKBig", "Enabled",        1);
        c.bigRefLeg        = IniFloat("FootIKBig", "RefLegLength",   0.938f);
        c.bigMinScale      = IniFloat("FootIKBig", "MinScale",       1.25f);
        c.bigMaxScale      = IniFloat("FootIKBig", "MaxScale",       4.0f);
        c.bigFootHeight    = IniFloat("FootIKBig", "DefaultFootHeight", 0.11f);
        // v15.3.6: flat ground = hands off (no lifted feet / shaking legs from the pull and the hard floor when the ground under the feet is flat)
        c.flatFix          = IniInt  ("FootIK", "FlatFix",    1);
        c.flatSlack        = IniFloat("FootIK", "FlatSlack",  0.04f);
        c.flatBand         = IniFloat("FootIK", "FlatBand",   0.006f);
        c.flatSpan         = IniFloat("FootIK", "FlatSpan",   0.020f);
        c.uprightMin       = IniFloat("FootIK", "UprightMin", 0.78f);
        if (c.flatSlack < 0.0f) c.flatSlack = 0.0f; if (c.flatSlack > 0.15f) c.flatSlack = 0.15f;
        if (c.flatBand < 0.0f) c.flatBand = 0.0f; if (c.flatBand > 0.05f) c.flatBand = 0.05f;
        if (c.flatSpan < 0.002f) c.flatSpan = 0.002f; if (c.flatSpan > 0.10f) c.flatSpan = 0.10f;
        if (c.uprightMin < 0.0f) c.uprightMin = 0.0f; if (c.uprightMin > 0.98f) c.uprightMin = 0.98f;
        if (c.bigRefLeg < 0.3f) c.bigRefLeg = 0.3f; if (c.bigRefLeg > 3.0f) c.bigRefLeg = 3.0f;
        if (c.bigMinScale < 1.05f) c.bigMinScale = 1.05f; if (c.bigMinScale > 4.0f) c.bigMinScale = 4.0f;
        if (c.bigMaxScale < c.bigMinScale) c.bigMaxScale = c.bigMinScale; if (c.bigMaxScale > 8.0f) c.bigMaxScale = 8.0f;
        if (c.bigFootHeight < 0.02f) c.bigFootHeight = 0.02f; if (c.bigFootHeight > 0.40f) c.bigFootHeight = 0.40f;
        g_actionGate       = IniInt  ("FootIK", "ActionGate",        1);
        g_actionHold       = IniFloat("FootIK", "ActionHoldSec",     0.35f);
        c.debug            = g.debug;
        if (c.weight < 0.0f) c.weight = 0.0f; if (c.weight > 1.0f) c.weight = 1.0f;
        if (c.soften < 0.0f) c.soften = 0.0f; if (c.soften > 1.0f) c.soften = 1.0f;
        if (c.rayUp < 0.1f) c.rayUp = 0.1f;
        if (c.rayDown < 0.3f) c.rayDown = 0.3f;
        if (c.plantHi < c.plantLo + 0.05f) c.plantHi = c.plantLo + 0.05f;
        if (c.maxShift < 0.05f) c.maxShift = 0.05f; if (c.maxShift > 0.6f) c.maxShift = 0.6f;
        if (c.tiltMaxDeg < 0.0f) c.tiltMaxDeg = 0.0f; if (c.tiltMaxDeg > 55.0f) c.tiltMaxDeg = 55.0f;
        if (c.aimKeepAnim < 0.0f) c.aimKeepAnim = 0.0f; if (c.aimKeepAnim > 1.0f) c.aimKeepAnim = 1.0f;
        if (c.floorTol < 0.0f) c.floorTol = 0.0f; if (c.floorTol > 0.05f) c.floorTol = 0.05f;
        if (c.weightSmooth < 0.01f) c.weightSmooth = 0.01f;
        if (c.targetSmooth < 0.01f) c.targetSmooth = 0.01f;
        if (c.normalSmooth < 0.01f) c.normalSmooth = 0.01f;
        if (c.pelvisSmooth < 0.02f) c.pelvisSmooth = 0.02f;
        if (c.pelvisDownSpeed < 0.2f) c.pelvisDownSpeed = 0.2f;
        if (c.pelvisUpSpeed < 0.2f) c.pelvisUpSpeed = 0.2f;
    }
    {   // v15.3: [AnimDisable] - any number of animation slots; while one plays, BodyLean + WASD movement are off
        mmab::Config& c = g_ab.cfg;
        c.enabled       = IniInt  ("AnimDisable", "Enabled",       1);
        c.minBlend      = IniFloat("AnimDisable", "MinBlend",      0.10f);
        c.releaseDelay  = IniFloat("AnimDisable", "ReleaseDelay",  0.0f);
        c.fadeTime      = IniFloat("AnimDisable", "FadeTime",      0.10f);
        c.keepMouseTilt = IniInt  ("AnimDisable", "KeepMouseTilt", 0);
        if (c.minBlend < 0.0f) c.minBlend = 0.0f; if (c.minBlend > 1.0f) c.minBlend = 1.0f;
        if (c.releaseDelay < 0.0f) c.releaseDelay = 0.0f;
        if (c.fadeTime < 0.0f) c.fadeTime = 0.0f;
        std::vector<char> buf(8192);                       // the whole section, however many slots it has (the buffer grows until it fits)
        for (;;) {
            DWORD got = GetPrivateProfileSectionA("AnimDisable", buf.data(), (DWORD)buf.size(), g_iniPath);
            if (got + 2 < (DWORD)buf.size() || buf.size() >= (size_t)(32u << 20)) break;
            buf.resize(buf.size() * 2);
        }
        g_abBad = 0;
        g_ab.Load(buf.data(), &g_abBad);
        g_ab.Reset();
    }
    {   // v15.3.4: [Carry] - a grabbed / carried ped or vehicle: the body stops leaning / tilting / lagging so the grabbed thing stays locked
        mmcarry::Config& c = g_carry.cfg;
        c.enabled      = IniInt  ("Carry", "Enabled",      1);
        c.leanScale    = IniFloat("Carry", "LeanScale",    0.0f);
        c.keepTurnLag  = IniInt  ("Carry", "KeepTurnLag",  0);
        c.fadeTime     = IniFloat("Carry", "FadeTime",     0.15f);
        c.releaseDelay = IniFloat("Carry", "ReleaseDelay", 0.35f);
        if (c.leanScale < 0.0f) c.leanScale = 0.0f; if (c.leanScale > 1.0f) c.leanScale = 1.0f;
        if (c.fadeTime < 0.0f) c.fadeTime = 0.0f; if (c.fadeTime > 2.0f) c.fadeTime = 2.0f;
        if (c.releaseDelay < 0.0f) c.releaseDelay = 0.0f; if (c.releaseDelay > 5.0f) c.releaseDelay = 5.0f;
        if (!c.enabled) g_carry.Reset();
    }
    {   // v15.2: turn-in-place model configuration (values from [TurnInPlace] / [Steer] / [Aiming])
        mmleg::tip::Cfg& t = g_tipCfg;
        t.smooth = g5.smooth; t.movingSmooth = g8.movingSmooth; t.maxRate = g5.maxRate; t.maxAngle = g5.maxAngle; t.lowSpeed = g5.maxSpeed;
        t.speedSmooth = g9.speedSmooth; t.limitRate = g9.limitRate; t.aimSmooth = g9.aimSmooth; t.aimMaxLag = g9.aimMaxLag;
        t.gradual = g9.gradualTurn;
        if (t.lowSpeed < 0.3f) t.lowSpeed = 0.3f;
    }
    {
        char name[MAX_PATH];
        GetPrivateProfileStringA("Stage4", "Database", "MotionMatching.mmdb", name, sizeof name, g_iniPath);
        // relative names live next to the INI
        if (strchr(name, ':') || name[0] == '\\' || name[0] == '/') {
            _snprintf(g2.mmPath, MAX_PATH, "%s", name);
        } else {
            char dir[MAX_PATH];
            _snprintf(dir, MAX_PATH, "%s", g_iniPath);
            dir[MAX_PATH - 1] = 0;
            char* sl = strrchr(dir, '\\');
            if (sl) *(sl + 1) = 0;
            _snprintf(g2.mmPath, MAX_PATH, "%s%s", dir, name);
        }
        g2.mmPath[MAX_PATH - 1] = 0;
    }

    if (g.maxBlendRate < 0.25f)       g.maxBlendRate = 0.25f;
    if (g.maxBlendRate > 40.0f)       g.maxBlendRate = 40.0f;
    if (g.instantThreshold < g.maxBlendRate) g.instantThreshold = g.maxBlendRate;
    if (g.logIntervalFrames < 10)     g.logIntervalFrames = 10;
}

// ----------------------------------------------------------------------------
// Association list access (SEH guarded, POD only)
// ----------------------------------------------------------------------------
struct Diag {
    uintptr_t clumpOffset;
    uintptr_t data;
    uintptr_t w[4];
    int       headWord;
    int       faulted;
};

// Returns number of associations collected, or -1 if the anim-data slot is unusable.
static int CollectAssocs(RpClump* clump, CAnimBlendAssociation** out, int maxOut, Diag& d) {
    memset(&d, 0, sizeof d);
    d.headWord = -1;
    int n = 0;
    int result = 0;
    __try {
        uintptr_t off = *(volatile uintptr_t*)ADDR_CLUMP_OFFSET;
        d.clumpOffset = off;
        if (off == 0 || off > 0x1000) {
            result = -1;
        } else {
            uintptr_t data = *(volatile uintptr_t*)((uintptr_t)clump + off);
            d.data = data;
            if (!data) {
                result = -1;
            } else {
                uintptr_t first = 0;
                for (int w = 0; w < 4; ++w) {
                    uintptr_t p = *(volatile uintptr_t*)(data + w * 4);
                    d.w[w] = p;
                    if (first == 0 && p >= 0x10000 &&
                        *(volatile uintptr_t*)(p - 4) == ADDR_ASSOC_VTABLE) {
                        first = p - 4;
                        d.headWord = w;
                    }
                }
                uintptr_t cur = first;
                while (cur && n < maxOut) {
                    if (*(volatile uintptr_t*)cur != ADDR_ASSOC_VTABLE) break;
                    out[n++] = (CAnimBlendAssociation*)cur;
                    uintptr_t nextLink = *(volatile uintptr_t*)(cur + 4); // m_link.next (m_link @ +0x4)
                    if (!nextLink || nextLink == data + (uintptr_t)d.headWord * 4) break;
                    cur = nextLink - 4;
                }
                result = n;
            }
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        d.faulted = 1;
        result = n;
    }
    return result;
}

static const char* SafeGroupName(int group) {
    const char* r = "?";
    __try {
        if (group >= 0 && group < 200) {
            char* s = CAnimManager::GetAnimGroupName(group);
            if (s) r = s;
        }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        r = "?";
    }
    return r;
}

// ----------------------------------------------------------------------------
// v15.2: "is CJ really in a vehicle?"
// ped->m_pVehicle is NOT cleared when a living ped gets out (it only means "the vehicle I am in / entering / leaving / used last"), so every
// v15 check of the form "ped->m_pVehicle != nullptr" stayed true after the first car or bike ride and switched turn-in-place, steering, slope lean,
// foot IK and feet lean off for the rest of the session. The real state is (a) the ped's own in-vehicle flag where this SDK declares it and (b) the
// player's vehicle animation groups (enter / sit / exit) while they play.
// ----------------------------------------------------------------------------
static bool GroupIsVehicleAnim(int group) {
    static signed char cache[200];
    static bool init = false;
    if (!init) { memset(cache, -1, sizeof cache); init = true; }
    if (group < 0 || group >= 200) return false;
    if (cache[group] >= 0) return cache[group] != 0;
    const char* nm = SafeGroupName(group);
    char low[48]; size_t i = 0;
    for (; nm && nm[i] && i < sizeof(low) - 1; ++i) low[i] = (char)((nm[i] >= 'A' && nm[i] <= 'Z') ? nm[i] + 32 : nm[i]);
    low[i] = 0;
    bool veh = false;
    static const char* const key[] = { "car", "bike", "bmx", "quad", "kart", "boat", "heli", "plane", "coach", "bus", "van", "truck", "tank", "train", "driveby" };
    if (strcmp(low, "?") != 0 && strstr(low, "carry") == nullptr)
        for (size_t k = 0; k < sizeof(key) / sizeof(key[0]); ++k) if (strstr(low, key[k])) { veh = true; break; }
    cache[group] = veh ? 1 : 0;
    return veh;
}
static void UpdateVehAnim(CAnimBlendAssociation** list, int n) {
    bool v = false;
    for (int i = 0; i < n && !v; ++i)
        if (list[i]->m_fBlendAmount > 0.3f && GroupIsVehicleAnim((int)list[i]->m_nAnimGroup)) v = true;
    g_vehAnim = v;
}
// -1 = this SDK has no such flag, 0 / 1 = the ped's own "is in a vehicle" bit (same compile-time technique as MmDucking below)
template <class P> static int MmInVehFlag(P* p) {
    (void)p;
    if constexpr (requires { p->bInVehicle; })                    return p->bInVehicle ? 1 : 0;
    else if constexpr (requires { p->m_nPedFlags.bInVehicle; })   return p->m_nPedFlags.bInVehicle ? 1 : 0;
    else if constexpr (requires { p->m_nFlags.bInVehicle; })      return p->m_nFlags.bInVehicle ? 1 : 0;
    else if constexpr (requires { p->m_bInVehicle; })             return p->m_bInVehicle ? 1 : 0;
    else return -1;
}
template <class P> static constexpr bool MmInVehFlagKnown() {   // compile-time only (never dereferences anything)
    return requires(P* p) { p->bInVehicle; } || requires(P* p) { p->m_nPedFlags.bInVehicle; } ||
           requires(P* p) { p->m_nFlags.bInVehicle; } || requires(P* p) { p->m_bInVehicle; };
}
static bool MmInVehicle(CPed* ped) {
    if (!ped->m_pVehicle) return false;
    if (!g9.vehicleFix) return true;               // v15 behaviour (A/B switch)
    if (g_vehAnim) return true;
    return MmInVehFlag(ped) == 1;                  // flag unknown (-1) and no vehicle animation: the pointer alone is stale
}

// ----------------------------------------------------------------------------
// Diagnostics dump
// ----------------------------------------------------------------------------
// CAnimBlendAssociation +0x10 = the animation's hierarchy, whose first dword is the hash of its NAME (CKeyGen::GetUppercaseKey, m_hashKey).
template <class A> static uintptr_t AssocHierPtr(A* a) {
    if constexpr (requires { a->m_pHierarchy; })               return (uintptr_t)a->m_pHierarchy;
    else if constexpr (requires { a->m_pAnimBlendHierarchy; }) return (uintptr_t)a->m_pAnimBlendHierarchy;
    else return *(uintptr_t*)((char*)a + 0x10);
}
static uint32_t AssocNameHash(CAnimBlendAssociation* a) {
    __try {
        uintptr_t h = AssocHierPtr(a);
        if (h < 0x10000 || (h & 3)) return 0;
        return *(uint32_t*)h;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return 0; }
}
static void DumpState(CPlayerPed* ped, RpClump* clump, CAnimBlendAssociation** list, int n, const Diag& d) {
    Log("---- DUMP frame=%u ----", g_frame);
    Log("player move speed: x=%.4f y=%.4f z=%.4f  horiz=%.4f",
        ped->m_vecMoveSpeed.x, ped->m_vecMoveSpeed.y, ped->m_vecMoveSpeed.z,
        sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y));
    Log("clump=%p clumpOffset=0x%X animData=0x%X headWord=%d words=[%X %X %X %X] assocs=%d",
        (void*)clump, (unsigned)d.clumpOffset, (unsigned)d.data, d.headWord,
        (unsigned)d.w[0], (unsigned)d.w[1], (unsigned)d.w[2], (unsigned)d.w[3], n);
    for (int i = 0; i < n; ++i) {
        CAnimBlendAssociation* a = list[i];
        Log("  [%2d] %p animId=%d group=%d(%s) blend=%.3f delta=%.3f time=%.3f speed=%.3f flags=0x%04X "
            "play=%d loop=%d partial=%d move=%d freezeT=%d indestr=%d hash=0x%08X",
            i, (void*)a, (int)a->m_nAnimId, (int)a->m_nAnimGroup, SafeGroupName(a->m_nAnimGroup),
            a->m_fBlendAmount, a->m_fBlendDelta, a->m_fCurrentTime, a->m_fSpeed,
            (unsigned)a->m_nFlags, (int)a->m_bPlaying, (int)a->m_bLooped, (int)a->m_bPartial,
            (int)a->m_bEnableMovement, (int)a->m_bFreezeTranslation, (int)a->m_bIndestructible, (unsigned)AssocNameHash(a));
    }
    Log("animdisable: slots=%u active=%d weight=%.2f (the 'hash=' of an animation above can be pasted into [AnimDisable] as Anim=0x...)", (unsigned)g_ab.entries.size(), (int)g_ab.active, g_ab.weight);
    double avg = g_costSamples ? g_costAccumUs / g_costSamples : 0.0;
    Log("perf: avg=%.2f us/frame max=%.2f us samples=%u  blend-clamps applied=%u",
        avg, g_costMaxUs, g_costSamples, g_clampedTotal);
}

// ----------------------------------------------------------------------------
// Per-frame logic
// ----------------------------------------------------------------------------
// ----------------------------------------------------------------------------
// Stage 2: momentum via playback speed
// ----------------------------------------------------------------------------
static const int MAX_LOCO = 24;
static int g_locoGroup[MAX_LOCO];
static int g_locoAnim[MAX_LOCO];
static int g_locoCount = 0;

struct SpeedSlot {
    uintptr_t assoc;
    int       group;
    int       anim;
    float     base;          // speed the game wants (without our factor)
    float     written;       // last speed we wrote (-1000 = none yet)
    float     target;        // blend the game wants
    float     smooth;        // blend we apply (low-passed)
    float     writtenBlend;  // last blend we wrote (-1000 = none yet)
    float     prevSmooth;    // smooth blend of the previous frame (direction detection)
    float     factor;        // low-passed playback-speed factor
};
static SpeedSlot g_slots[MAX_ASSOCS];
static int       g_slotCount = 0;

static bool IsLoco(int group, int anim) {
    for (int i = 0; i < g_locoCount; ++i)
        if (g_locoGroup[i] == group && g_locoAnim[i] == anim) return true;
    return false;
}

static void LearnLoco(int group, int anim, float hs) {
    if (IsLoco(group, anim) || g_locoCount >= MAX_LOCO) return;
    g_locoGroup[g_locoCount] = group;
    g_locoAnim[g_locoCount]  = anim;
    ++g_locoCount;
    Log("learned locomotion clip: group=%d(%s) animId=%d (horizontal speed %.4f)",
        group, SafeGroupName(group), anim, hs);
}

static float Clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

static float g_frameDt = 0.02f;

static float FrameDt() {
    static LARGE_INTEGER last = { 0 };
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    float dt = 0.02f;
    if (last.QuadPart != 0 && g_qpf.QuadPart != 0)
        dt = (float)((double)(now.QuadPart - last.QuadPart) / (double)g_qpf.QuadPart);
    last = now;
    if (dt < 0.001f) dt = 0.001f;
    if (dt > 0.1f)   dt = 0.1f;
    return dt;
}

static void ApplyMomentum(CAnimBlendAssociation** list, int n, float hs) {
    // Learn: the dominant looping full-body clip while CJ really moves is locomotion.
    int dom = -1;
    float best = 0.0f;
    for (int i = 0; i < n; ++i) {
        CAnimBlendAssociation* a = list[i];
        if (!a->m_bLooped || a->m_bPartial || !a->m_bEnableMovement) continue;   // idle has movement=0
        if (a->m_fBlendAmount > best) { best = a->m_fBlendAmount; dom = i; }
    }
    if (dom >= 0 && best >= 0.9f && hs > g.learnMinSpeed)
        LearnLoco((int)list[dom]->m_nAnimGroup, (int)list[dom]->m_nAnimId, hs);

    const float dt = g_frameDt;
    const float blendAlpha  = (g.blendSmoothTime > 0.001f) ? (1.0f - expf(-dt / g.blendSmoothTime)) : 1.0f;
    const float factorAlpha = 1.0f - expf(-dt / 0.05f);

    SpeedSlot newSlots[MAX_ASSOCS];
    int newCount = 0;
    for (int i = 0; i < n; ++i) {
        CAnimBlendAssociation* a = list[i];
        if (!a->m_bLooped || a->m_bPartial || !a->m_bEnableMovement) continue;
        int grp = (int)a->m_nAnimGroup;
        int id  = (int)a->m_nAnimId;
        if (!IsLoco(grp, id)) continue;

        SpeedSlot s;
        bool found = false;
        for (int k = 0; k < g_slotCount; ++k) {
            if (g_slots[k].assoc == (uintptr_t)a && g_slots[k].group == grp && g_slots[k].anim == id) {
                s = g_slots[k];
                found = true;
                break;
            }
        }
        if (!found) {
            s.assoc = (uintptr_t)a; s.group = grp; s.anim = id;
            s.base = a->m_fSpeed;   s.written = -1000.0f;
            s.target = a->m_fBlendAmount; s.smooth = a->m_fBlendAmount;
            s.writtenBlend = -1000.0f;    s.prevSmooth = a->m_fBlendAmount;
            s.factor = 1.0f;
        }

        // --- blend smoothing: the game sets walk/run/sprint blend directly each frame ---
        float cb = a->m_fBlendAmount;
        if (s.writtenBlend < -100.0f || fabsf(cb - s.writtenBlend) > 1e-4f) s.target = cb; // game changed it
        s.smooth += (s.target - s.smooth) * blendAlpha;
        a->m_fBlendAmount = s.smooth;
        s.writtenBlend = s.smooth;

        // --- playback-speed ramp ---
        float cur = a->m_fSpeed;
        if (s.written < -100.0f || fabsf(cur - s.written) > 1e-4f) s.base = cur; // game changed it

        float blend = Clamp01(s.smooth);
        float d = s.smooth - s.prevSmooth;
        s.prevSmooth = s.smooth;
        float t = blend * blend * (3.0f - 2.0f * blend);   // smoothstep
        float tgt = 1.0f;
        if (d > 0.002f || a->m_fBlendDelta > 0.01f)        tgt = g.startScale + (1.0f - g.startScale) * t;
        else if (d < -0.002f || a->m_fBlendDelta < -0.01f) tgt = g.stopScale  + (1.0f - g.stopScale)  * t;
        s.factor += (tgt - s.factor) * factorAlpha;

        a->m_fSpeed = s.base * s.factor;
        s.written = a->m_fSpeed;
        if (newCount < MAX_ASSOCS) newSlots[newCount++] = s;
    }
    if (newCount > 0) memcpy(g_slots, newSlots, sizeof(SpeedSlot) * (size_t)newCount);
    g_slotCount = newCount;
}

// ----------------------------------------------------------------------------
// Stage 3 (EXPERIMENTAL): upper-body lean by rotating skeleton bone matrices.
//   * Lean targets are computed each game frame from CJ's acceleration.
//   * Bone matrices are modified in a ped-render hook (needs Events::pedRenderEvent;
//     the build compiles without it, in which case lean stays inactive).
//   * GetAnimHierarchyFromSkinClump is called at 0x734A40 (1.0 US, from a decompile;
//     NOT verified against the SDK). The hierarchy is validated before use and the
//     feature disables itself (with a log line) if anything looks wrong.
// ----------------------------------------------------------------------------
static const uintptr_t ADDR_GET_SKIN_HIER = 0x734A40;
typedef void* (__cdecl *GetSkinHierFn)(void* clump);
struct NodeInfoRaw { int nodeId; int nodeIndex; int flags; void* frame; };
static const int LEAN_PIVOT_NODE_ID = 3;   // spine1; its subtree = upper body

static bool  g_leanBroken      = false;
static bool  g_leanHookPresent = false;
static bool  g_leanDumped      = false;
static bool  g_leanTreeLogged  = false;
static int   g_leanFails       = 0;
static float g_leanRollDeg     = 0.0f;
static float g_leanPitchDeg    = 0.0f;
static float g_torsoYawDeg     = 0.0f;
static float g_headYawDeg      = 0.0f;
static float g_prevVelX = 0.0f, g_prevVelY = 0.0f;
static bool  g_prevVelValid    = false;
static float g_lastPivot[16];
static bool  g_lastPivotValid  = false;

static float ClampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
// Exponential approach with a hard speed limit (units/s): no snaps, no matter how the target jumps.
static float SlewTo(float cur, float tgt, float timeConst, float maxSpeed, float dt) {
    float a = 1.0f - expf(-dt / timeConst);
    float d = (tgt - cur) * a;
    float md = maxSpeed * dt;
    if (d >  md) d =  md;
    if (d < -md) d = -md;
    return cur + d;
}
static float Deadzone(float v, float dz) { return v > dz ? v - dz : (v < -dz ? v + dz : 0.0f); }
static float g_leanPrevHeading = 0.0f, g_leanOmega = 0.0f;
static bool  g_leanHeadingValid = false;

// ----------------------------------------------------------------------------
// v15.3 [AnimDisable]: while any listed animation plays (by name, id, group:id, group:*, or raw name hash) BodyLean and WASD movement are off,
// on the ground and in the air alike (the test only looks at the player's animation associations, never at the ground state). It ends the
// moment none of the listed animations plays any more (ReleaseDelay / FadeTime in the INI make that gradual if wanted).
// ----------------------------------------------------------------------------
static void AnimDisableUpdate(CAnimBlendAssociation** list, int n) {
    if (!g_ab.cfg.enabled || g_ab.entries.empty()) { if (g_ab.active || g_ab.weight > 0.0f) g_ab.Reset(); return; }
    mmab::Assoc as[MAX_ASSOCS];
    int m = 0;
    for (int i = 0; i < n && m < MAX_ASSOCS; ++i) {
        CAnimBlendAssociation* a = list[i];
        as[m].group = (int)a->m_nAnimGroup; as[m].id = (int)a->m_nAnimId; as[m].hash = AssocNameHash(a);
        as[m].blend = a->m_fBlendAmount; as[m].playing = a->m_bPlaying != 0; as[m].groupName = SafeGroupName(a->m_nAnimGroup);
        ++m;
    }
    g_ab.Update(as, m, g_frameDt);
    if (g_ab.firstHit >= 0) {
        Log("animdisable: slot '%s' matched for the first time (group %d id %d name hash 0x%08X): BodyLean + WASD movement are off while it plays",
            g_ab.entries[(size_t)g_ab.firstHit].text, g_ab.lastGroup, g_ab.lastId, (unsigned)g_ab.lastHash);
        g_ab.ClearFirstHit();
    }
    if (g_ab.edge && g.debug) Log("animdisable: %s", g_ab.active ? "listed animation playing -> BodyLean + WASD off" : "no listed animation playing -> BodyLean + WASD back on");
}

// ----------------------------------------------------------------------------
// v15.3.4 [Carry]: while a ped / vehicle is grabbed (hold task, attached to the player, or hanging on a rig attached to the player) every effect
// that moves the SKELETON at render time fades out (see mm_carry.h for why): OnPedRenderLeanPart scales all BodyLean channels by
// g_carry.LeanFactor(), UpdateVisYaw switches the display-yaw lag / turn-in-place off. Foot IK stays on (it only plants the feet).
//   sources: (1) MM_SetCarry from AttachSync (knows the hold-task case), (2) the scan below (a ped whose attach chain reaches the player).
// ----------------------------------------------------------------------------
template <class Pool> static bool CarryScanPeds(Pool* pool, const void* player) {
    if constexpr (requires { pool->GetAt(0); pool->m_nSize; }) {
        if (!pool) return false;                                        // pools do not exist yet (start-up / loading)
        for (int i = 0; i < pool->m_nSize; ++i) {
            CPed* o = (CPed*)pool->GetAt(i);
            if (!o || (const void*)o == player) continue;
            if constexpr (requires { o->m_pAttachedTo; }) { if (mmcarry::ChainReaches<CPhysical>(o, player)) return true; }
        }
    }
    return false;
}
static bool CarryScanOwn(const void* player) {      // no C++ objects here: __try is allowed (a stale pointer must not count as a plugin fault)
    __try { return CarryScanPeds(CPools::ms_pPedPool, player); }
    __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
static void CarryUpdate(CPlayerPed* ped) {
    bool want = false;
    if (g_carry.cfg.enabled && ped) {
        if (g_carryExt && mmcarry::Fresh((unsigned)GetTickCount(), g_carryExtStamp, 300u)) want = true;
        static unsigned s_scanFrame = 0;
        if (!want && (unsigned)(g_frame - s_scanFrame) >= 3u) { s_scanFrame = g_frame; g_carryOwn = CarryScanOwn((const void*)ped); }   // ~20 scans / s is plenty, the fade smooths it
        if (!want) want = g_carryOwn;
        else g_carryOwn = false;
    } else g_carryOwn = false;
    g_carry.Update(want, g_frameDt);
    if (g_carry.edge && g_carryLogged < 60) {
        ++g_carryLogged;
        const char* src = (g_carryExt && mmcarry::Fresh((unsigned)GetTickCount(), g_carryExtStamp, 300u)) ? "reported by AttachSync" : (g_carryOwn ? "own scan: ped attached to the player" : "no source any more");
        if (g_carry.active) Log("carry: something is grabbed / carried (%s) -> BodyLean x%.2f, turn lag %s", src, g_carry.cfg.leanScale, g_carry.cfg.keepTurnLag ? "kept" : "off");
        else                Log("carry: released (%s) -> BodyLean and turn lag fade back in", src);
    }
}

static void UpdateLean(CPlayerPed* ped, bool airborne) {
    const float dt = g_frameDt;
    float vx = ped->m_vecMoveSpeed.x * 50.0f;   // units/frame -> approx m/s
    float vy = ped->m_vecMoveSpeed.y * 50.0f;
    float sp = sqrtf(vx * vx + vy * vy);
    float rollT = 0.0f, pitchT = 0.0f, torsoT = 0.0f, headT = 0.0f, hipT = 0.0f, dropT = 0.0f;
    {   // heading-based turn rate, low-passed
        CVector& fw = ped->GetForward();
        float hd = atan2f(-fw.x, fw.y);
        if (g_leanHeadingValid && dt > 0.0005f) {
            float dth = hd - g_leanPrevHeading;
            while (dth >  3.14159265f) dth -= 6.2831853f;
            while (dth < -3.14159265f) dth += 6.2831853f;
            g_leanOmega += (ClampF(dth / dt, -8.0f, 8.0f) - g_leanOmega) * (1.0f - expf(-dt / 0.10f));
        }
        g_leanPrevHeading = hd; g_leanHeadingValid = true;
    }
    // v15.2: in the air (jump / fall / sky) the movement-driven lean (speed lean, roll / pitch from acceleration, sprint drop) and the A / D key steering
    // are OFF; the mouse-driven turn-rate yaw of hips / torso / head below stays on. [Airborne] SpeedLean / SteerKeys switch them back on.
    const bool inAir = airborne || g_airReal;
    const bool abOn = g_ab.active;                        // v15.3 [AnimDisable]: a listed animation is playing
    const bool abMouse = g_ab.cfg.keepMouseTilt != 0;     // ... keep only the mouse-driven yaw
    const bool moveLeanOk = (!inAir || g9.airSpeedLean) && !abOn;
    if (g_prevVelValid && dt > 0.0005f && !airborne && (sp > 1.0f || inAir)) {
        float ax = (vx - g_prevVelX) / dt;
        float ay = (vy - g_prevVelY) / dt;
        float isp = sp > 0.001f ? 1.0f / sp : 0.0f;
        float fx = vx * isp, fy = vy * isp;    // forward ~ velocity direction
        float rx = fy,      ry = -fx;          // right of forward (Z up)
        float aLong = ax * fx + ay * fy;
        float aLat  = ax * rx + ay * ry;
        float sf = ClampF((sp - 2.0f) / (g3.speedLeanRef - 2.0f), 0.0f, 1.0f);
        if (moveLeanOk && sp > 1.0f) {
            rollT  = ClampF(g.rollSign  * g.rollPerAccel  * aLat,  -g.maxRollDeg,  g.maxRollDeg);
            pitchT = ClampF(g.pitchSign * g.pitchPerAccel * aLong, -g.maxPitchDeg, g.maxPitchDeg);
            // forward lean that grows with speed (the sprint lean in the reference clip)
            pitchT = ClampF(pitchT + g.pitchSign * g3.speedLeanDeg * sf * sf * (3.0f - 2.0f * sf), -g.maxPitchDeg - g3.speedLeanDeg, g.maxPitchDeg + g3.speedLeanDeg);
        }
        // turn rate (rad/s, left positive) from the ped's HEADING (much less noisy than v x a),
        // with a dead zone so straight running never twitches the head
        if (moveLeanOk && sp > 1.0f) dropT = g7.sprintDrop * sf * sf;  // v14: sprint crouch, grows with speed
        if (!abOn || abMouse) {                                   // v15.3: [AnimDisable] without KeepMouseTilt switches the turn yaw off as well
        float omega = Deadzone(ClampF(g_leanOmega, -6.0f, 6.0f), g3.turnDeadzone);
        hipT = ClampF(g.yawSign * omega * g7.hipLead * 57.29578f, -g7.maxHipDeg, g7.maxHipDeg);   // v14: hips lead into the turn
        torsoT = ClampF(g.yawSign * omega * g.torsoLead * 57.29578f, -g.maxTorsoYawDeg, g.maxTorsoYawDeg);
        headT  = ClampF(g.yawSign * omega * g.headLead  * 57.29578f, -g.maxHeadYawDeg,  g.maxHeadYawDeg);
        }
    }
    {   // v15: A / D intent (the head leads, then the shoulders, then the hips, and the body banks into the turn BEFORE the heading has changed)
        bool allowed = g8.steer && !abOn && !airborne && (!g_airReal || g9.airSteerKeys) && !MmInVehicle(ped) && !g_aiming && GameWindowFocused();
        if (abOn) g_steerAxis = 0.0f;                              // v15.3: A / D steering is off at once, not eased out
        float raw = 0.0f;
        if (allowed) raw = ((GetAsyncKeyState(g8.keyL) & 0x8000) ? 1.0f : 0.0f) - ((GetAsyncKeyState(g8.keyR) & 0x8000) ? 1.0f : 0.0f);
        g_steerAxis = mmleg::steer::SmoothAxis(g_steerAxis, raw, dt > 0.05f ? 0.05f : dt, g8.c);
        if (fabsf(g_steerAxis) > 0.01f) {
            mmleg::steer::Out o = mmleg::steer::Intent(g_steerAxis, sp, g8.c);
            rollT  += g.rollSign * o.roll;
            hipT   += g.yawSign * o.hipYaw;
            torsoT += g.yawSign * o.torsoYaw;
            headT  += g.yawSign * o.headYaw;
            hipT   = ClampF(hipT,   -g7.maxHipDeg, g7.maxHipDeg);
            torsoT = ClampF(torsoT, -g.maxTorsoYawDeg, g.maxTorsoYawDeg);
            headT  = ClampF(headT,  -g.maxHeadYawDeg,  g.maxHeadYawDeg);
        }
    }
#ifdef MM_PEDMATH
    {   // v15: lean INTO a hill (uphill forward, downhill a little back, across a slope towards the uphill side)
        float tp = 0.0f, tr = 0.0f;
        if (g8.slope && !abOn && !airborne && !g_airReal && !MmInVehicle(ped) && sp > 0.25f) {
            float zA, zB, zR, zL;
            if (MmSlopeProbe(ped, &zA, &zB, &zR, &zL)) {
                mmleg::SlopeLean sl = mmleg::SlopeLeanFrom(zA, zB, zR, zL, 0.5f, g8.slopeUp, g8.slopeDown, g8.slopeRoll, g8.slopeMax, sp);
                tp = sl.pitchDeg; tr = sl.rollDeg;
            }
        }
        g_slopePitchDeg = SlewTo(g_slopePitchDeg, tp, 0.25f, 40.0f, dt > 0.05f ? 0.05f : dt);
        g_slopeRollDeg  = SlewTo(g_slopeRollDeg,  tr, 0.25f, 40.0f, dt > 0.05f ? 0.05f : dt);
        pitchT += g.pitchSign * g_slopePitchDeg;
        rollT  += g.rollSign  * g_slopeRollDeg;
        float pm = g.maxPitchDeg + g3.speedLeanDeg + g8.slopeMax, rm = g.maxRollDeg + g8.c.bankDeg + g8.slopeMax;
        pitchT = ClampF(pitchT, -pm, pm);
        rollT  = ClampF(rollT,  -rm, rm);
    }
#endif
    g_prevVelX = vx; g_prevVelY = vy; g_prevVelValid = true;
    float sdt = dt > 0.05f ? 0.05f : dt;
    g_leanRollDeg  = SlewTo(g_leanRollDeg,  rollT,  g.leanSmoothTime, 120.0f, sdt);
    g_leanPitchDeg = SlewTo(g_leanPitchDeg, pitchT, g.leanSmoothTime * 1.5f, 80.0f, sdt);
    g_torsoYawDeg  = SlewTo(g_torsoYawDeg,  torsoT, g3.torsoSmooth, g3.torsoMaxRate, sdt);
    g_headYawDeg   = SlewTo(g_headYawDeg,   headT,  g3.headSmooth,  g3.headMaxRate,  sdt);
    g_hipYawDeg    = SlewTo(g_hipYawDeg,    hipT,   g7.hipSmooth,   220.0f, sdt);
    g_sprintDrop   = SlewTo(g_sprintDrop,   dropT,  0.15f,          0.30f,  sdt);
    if (g_ab.weight >= 1.0f) {   // v15.3: fully blocked: the lean state starts from zero again when the listed animation ends (no jump back to old values)
        g_leanRollDeg = g_leanPitchDeg = g_sprintDrop = 0.0f;
#ifdef MM_PEDMATH
        g_slopePitchDeg = g_slopeRollDeg = 0.0f;
#endif
        if (!abMouse) g_torsoYawDeg = g_headYawDeg = g_hipYawDeg = 0.0f;
    }
}

// Rotates the selected bones about the vertical (+Z) axis through (cx,cy,cz); positive = turn left.
static void RotZAbout(float* mats, const bool* sel, int num, float cx, float cy, float cz, float deg) {
    const float DEG = 0.01745329252f;
    float c = cosf(deg * DEG), sn = sinf(deg * DEG);
    for (int i = 0; i < num; ++i) {
        if (!sel[i]) continue;
        float* m = mats + i * 16;
        for (int k = 0; k < 4; ++k) {
            float x, y;
            if (k < 3) { x = m[k * 4]; y = m[k * 4 + 1]; }
            else       { x = m[12] - cx; y = m[13] - cy; }
            float x1 = x * c - y * sn, y1 = x * sn + y * c;
            if (k < 3) { m[k * 4] = x1; m[k * 4 + 1] = y1; }
            else       { m[12] = x1 + cx; m[13] = y1 + cy; }
        }
    }
}

// Rotates the selected bones about an arbitrary unit axis through (cx,cy,cz); right-handed.
static void RotAxisAbout(float* mats, const bool* sel, int num, float cx, float cy, float cz,
                         float ax, float ay, float az, float ang) {
    float c = cosf(ang), sn = sinf(ang);
    for (int i = 0; i < num; ++i) {
        if (!sel[i]) continue;
        float* m = mats + i * 16;
        for (int k = 0; k < 4; ++k) {
            float x, y, z;
            if (k < 3) { x = m[k * 4]; y = m[k * 4 + 1]; z = m[k * 4 + 2]; }
            else       { x = m[12] - cx; y = m[13] - cy; z = m[14] - cz; }
            float d = (ax * x + ay * y + az * z) * (1.0f - c);
            float rx = x * c + (ay * z - az * y) * sn + ax * d;
            float ry = y * c + (az * x - ax * z) * sn + ay * d;
            float rz = z * c + (ax * y - ay * x) * sn + az * d;
            if (k < 3) { m[k * 4] = rx; m[k * 4 + 1] = ry; m[k * 4 + 2] = rz; }
            else       { m[12] = rx + cx; m[13] = ry + cy; m[14] = rz + cz; }
        }
    }
}
static float g_leanFwdX = 0.0f, g_leanFwdY = 1.0f;   // CJ's horizontal facing, set before LeanApply

static uintptr_t g_dbgHier = 0, g_dbgMats = 0, g_dbgInfo = 0;
static int       g_dbgNum  = 0, g_dbgPivot = -1;

// Returns 0 on success, otherwise a failure code:
//   1 no hierarchy returned   2 bad node count / null pointers   3 node-flag stack error
//   4 pivot node id not found 5 parent ordering invalid          6 memory fault (exception)
static int LeanApply(void* clump, float rollDeg, float pitchDeg, float torsoYawDeg, float headYawDeg, float headPitchDeg) {
    __try {
        uintptr_t hier;
#ifdef MM_SDK_HIER
        hier = (uintptr_t)GetAnimHierarchyFromSkinClump((RpClump*)clump);
#else
        GetSkinHierFn fn = (GetSkinHierFn)ADDR_GET_SKIN_HIER;
        hier = (uintptr_t)fn(clump);
#endif
        g_dbgHier = hier;
        if (!hier) return 1;
        int num = *(volatile int*)(hier + 4);
        float* mats = *(float* volatile*)(hier + 8);
        NodeInfoRaw* info = *(NodeInfoRaw* volatile*)(hier + 16);
        g_dbgNum = num; g_dbgMats = (uintptr_t)mats; g_dbgInfo = (uintptr_t)info;
        if (num < 8 || num > 64 || !mats || !info) return 2;

        if (!g_leanDumped) {
            g_leanDumped = true;
            Log("lean: hierarchy=%p numNodes=%d matrices=%p nodeInfo=%p. Raw nodes (index id flags):",
                (void*)hier, num, (void*)mats, (void*)info);
            for (int i = 0; i < num; ++i)
                Log("lean:   [%2d] id=%d index=%d flags=%d", i, info[i].nodeId, info[i].nodeIndex, info[i].flags);
        }

        int parent[64];
        int stack[64];
        bool inSub[64];
        // RenderWare hierarchy flags (decoded from the logged CJ skeleton, which then forms a valid tree):
        //   bit 2 (push): remember this node's PARENT on a stack;
        //   bit 1 (pop) : after this node, the next node's parent is taken back from the stack.
        // The last node pops an empty stack, so underflow is allowed.
        int sp = 0, cur = -1, pivot = -1, neck = -1;
        for (int i = 0; i < num; ++i) {
            int fl = info[i].flags;
            parent[i] = cur;
            if (fl & 2) { if (sp >= 64) return 3; stack[sp++] = cur; }
            cur = i;
            if (fl & 1) cur = (sp > 0) ? stack[--sp] : -1;
            if (info[i].nodeId == LEAN_PIVOT_NODE_ID) pivot = i;
            if (info[i].nodeId == 5) neck = i;   // neck: its subtree is the head
        }
        if (pivot < 0) return 4;
        g_dbgPivot = pivot;
        for (int i = 0; i < num; ++i) {
            if (parent[i] >= i) return 5;                        // must precede its children
            inSub[i] = (i == pivot) || (parent[i] >= 0 && (parent[i] == pivot || inSub[parent[i]]));
        }

        if (!g_leanTreeLogged) {
            g_leanTreeLogged = true;
            char buf[600]; int len = 0;
            for (int i = 0; i < num && len < 560; ++i)
                len += _snprintf(buf + len, sizeof(buf) - len, "%d%s ", info[i].nodeId, inSub[i] ? "*" : "");
            buf[sizeof(buf) - 1] = 0;
            Log("lean: parent tree OK. pivot index=%d. node ids (* = rotated upper body): %s", pivot, buf);
        }

        float* pm = mats + pivot * 16;
        if (g_lastPivotValid && memcmp(pm, g_lastPivot, sizeof g_lastPivot) == 0) return 0; // already leaned this frame

        const float DEG = 0.01745329252f;
        float px = pm[12], py = pm[13], pz = pm[14];
        float fx = g_leanFwdX, fy = g_leanFwdY;               // forward (horizontal, unit)
        float rx = fy, ry = -fx;                              // right
        // roll about CJ's forward axis (+ = lean right), then pitch about CJ's right axis (+ = lean forward)
        RotAxisAbout(mats, inSub, num, px, py, pz, fx, fy, 0.0f, rollDeg * DEG);
        RotAxisAbout(mats, inSub, num, px, py, pz, rx, ry, 0.0f, -pitchDeg * DEG);
        // torso yaw about the spine1 joint, then head yaw about the (already moved) neck joint
        if (fabsf(torsoYawDeg) > 0.05f)
            RotZAbout(mats, inSub, num, pm[12], pm[13], pm[14], torsoYawDeg);
        if (neck >= 0 && (fabsf(headYawDeg) > 0.05f || fabsf(headPitchDeg) > 0.05f)) {
            bool inHead[64];
            for (int i = 0; i < num; ++i)
                inHead[i] = (i == neck) || (parent[i] >= 0 && (parent[i] == neck || inHead[parent[i]]));
            float* nm = mats + neck * 16;
            if (fabsf(headYawDeg) > 0.05f) RotZAbout(mats, inHead, num, nm[12], nm[13], nm[14], headYawDeg);
            // v14: look up out of a strong forward lean (rotation about CJ's right axis, + = nod up)
            if (fabsf(headPitchDeg) > 0.05f) RotAxisAbout(mats, inHead, num, nm[12], nm[13], nm[14], g_leanFwdY, -g_leanFwdX, 0.0f, headPitchDeg * DEG);
        }
        memcpy(g_lastPivot, pm, sizeof g_lastPivot);
        g_lastPivotValid = true;
        return 0;
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return 6;
    }
}


// ----------------------------------------------------------------------------
// STAGE 3b: foot IK (v15.3). The maths is mm_footik.h (port of ozz-animation foot_ik); this file only provides
//   * the skeleton access (RenderWare hierarchy, bone matrices are WORLD space, z up),
//   * the ground probe (collision rays + corpses),
//   * the gates (vehicle / jetpack / action clips / dead) and the once-per-frame / once-per-pose bookkeeping.
// Bone ids of CJ: left 41 thigh, 42 calf, 43 foot, 44 toe; right 51, 52, 53, 54; pelvis 1.
// ----------------------------------------------------------------------------
#ifdef MM_PEDMATH
static float Smooth01(float t) { t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t); return t * t * (3.0f - 2.0f * t); }

// Rebuilds the parent array from RenderWare hierarchy flags (same rules as the lean code).
static bool BuildParents(const NodeInfoRaw* info, int num, int* parent) {
    int stack[64]; int sp = 0, cur = -1;
    for (int i = 0; i < num; ++i) {
        int fl = info[i].flags;
        parent[i] = cur;
        if (fl & 2) { if (sp >= 64) return false; stack[sp++] = cur; }
        cur = i;
        if (fl & 1) cur = (sp > 0) ? stack[--sp] : -1;
    }
    for (int i = 0; i < num; ++i) if (parent[i] >= i) return false;
    return true;
}

static void SubtreeOf(const int* parent, int num, int root, bool* sel) {
    for (int i = 0; i < num; ++i) sel[i] = (i == root) || (parent[i] >= 0 && sel[parent[i]]);
}

static int FindNodeIdx(const NodeInfoRaw* info, int num, int id) {
    for (int i = 0; i < num; ++i) if (info[i].nodeId == id) return i;
    return -1;
}

static uintptr_t GetHierAddr(void* clump) {
#ifdef MM_SDK_HIER
    return (uintptr_t)GetAnimHierarchyFromSkinClump((RpClump*)clump);
#else
    GetSkinHierFn fn = (GetSkinHierFn)ADDR_GET_SKIN_HIER;
    return (uintptr_t)fn(clump);
#endif
}

// One place that turns a clump into (bone matrices, parents, leg rig). Used by the foot IK, the feet-lean posture and the swing-leg guard.
struct HierView { float* mats; int num; int parent[64]; mmleg::Rig rig; };
// 0 = ok; 1 no hierarchy; 2 bad counts; 3 bad tree; 4 leg bones missing
static int GetLegRig(void* clump, HierView& hv) {
    uintptr_t hier = GetHierAddr(clump);
    if (!hier) return 1;
    int num = *(volatile int*)(hier + 4);
    float* mats = *(float* volatile*)(hier + 8);
    NodeInfoRaw* info = *(NodeInfoRaw* volatile*)(hier + 16);
    if (num < 8 || num > 64 || !mats || !info) return 2;
    if (!BuildParents(info, num, hv.parent)) return 3;
    int pel = FindNodeIdx(info, num, 1);
    int L1 = FindNodeIdx(info, num, 41), L2 = FindNodeIdx(info, num, 42), L3 = FindNodeIdx(info, num, 43), L4 = FindNodeIdx(info, num, 44);
    int R1 = FindNodeIdx(info, num, 51), R2 = FindNodeIdx(info, num, 52), R3 = FindNodeIdx(info, num, 53), R4 = FindNodeIdx(info, num, 54);
    if (pel < 0 || L1 < 0 || L2 < 0 || L3 < 0 || L4 < 0 || R1 < 0 || R2 < 0 || R3 < 0 || R4 < 0) return 4;
    hv.mats = mats; hv.num = num;
    hv.rig.num = num; hv.rig.parent = hv.parent; hv.rig.pelvis = pel;
    hv.rig.hip[0] = L1; hv.rig.knee[0] = L2; hv.rig.ankle[0] = L3; hv.rig.toe[0] = L4;
    hv.rig.hip[1] = R1; hv.rig.knee[1] = R2; hv.rig.ankle[1] = R3; hv.rig.toe[1] = R4;
    return 0;
}

static bool  g_fkBroken   = false;
static int   g_fkFails    = 0;
static bool  g_fkAllowed  = true;          // set each tick (false while jetpack / action clip / dead / real fall)
static bool  g_fkActive   = false;
static int   g_fkWorldSpace = -1;          // -1 unknown, 0 model space, 1 world space

static bool g_castNoPeds = false;   // v13: the root probe ignores peds (a corpse does not carry CJ)
// v15.3.6: diagnostic: the last entities a foot probe found more than 3 cm above the root's ground (shown when the feet are held up, see FootIK::TakeFloorLog)
struct MmSurfEnt { void* p; int type, model, vis; unsigned frame; };
static MmSurfEnt g_surf[3] = { { 0, -1, -1, -1, 0 }, { 0, -1, -1, -1, 0 }, { 0, -1, -1, -1, 0 } };
static int g_surfN = 0;
template <class E> static void MmFillSurfEnt(E* e, MmSurfEnt& s) {       // template: a member this SDK lacks just drops out (like UsesColGet)
    if constexpr (requires { e->m_nType; }) s.type = (int)e->m_nType;
    if constexpr (requires { e->m_nModelIndex; }) s.model = (int)e->m_nModelIndex;
    if constexpr (requires { e->m_bIsVisible; }) s.vis = e->m_bIsVisible ? 1 : 0;
}
static void MmNoteSurfEnt(void* ent) {
    CEntity* e = (CEntity*)ent; MmSurfEnt s = { ent, -1, -1, -1, g_frame };
    __try { MmFillSurfEnt(e, s); } __except (EXCEPTION_EXECUTE_HANDLER) {}
    for (int i = 0; i < 3; ++i) if (g_surf[i].p == ent) { g_surf[i] = s; return; }
    g_surf[g_surfN++ % 3] = s;
}
static void MmLogSurfEnts() {
    for (int i = 0; i < 3; ++i) if (g_surf[i].p)
        Log("footik: foot probe surface entity %d: type=%d (1 building, 2 vehicle, 3 ped, 4 object) model=%d visible=%d seen %u frames ago", i, g_surf[i].type, g_surf[i].model, g_surf[i].vis, g_frame - g_surf[i].frame);
}
#if defined(MM_COLL) || defined(MM_COLL_NOPED)
// Collision-based ground probe: includes buildings, vehicles, peds and objects. CJ's own collision is
// switched off for the duration of the (synchronous) cast and always restored.
static CPed* g_castPed = nullptr;

// v11: the SDK version on the runner has no CPed::m_bUsesCollision and a different CWorld::ProcessVerticalLine arity
// (build log: C2039 / C2660). Both are resolved at compile time against whatever the SDK really declares, so no
// signature is guessed. Dependent template parameters make the unavailable forms drop out instead of erroring.
template <class P> static bool UsesColGet(P* p) {
    if constexpr (requires { p->m_bUsesCollision; })          return (bool)p->m_bUsesCollision;
    else if constexpr (requires { p->m_nFlags.bUsesCollision; }) return (bool)p->m_nFlags.bUsesCollision;
    else if constexpr (requires { p->bUsesCollision; })       return (bool)p->bUsesCollision;
    else return true;
}
template <class P> static void UsesColSet(P* p, bool v) {
    if constexpr (requires { p->m_bUsesCollision = v; })          p->m_bUsesCollision = v;
    else if constexpr (requires { p->m_nFlags.bUsesCollision = v; }) p->m_nFlags.bUsesCollision = v;
    else if constexpr (requires { p->bUsesCollision = v; })       p->bUsesCollision = v;
}
template <class W = CWorld>
static bool CallProcessVerticalLine(CVector& o, float dist, CColPoint& cp, CEntity*& e, bool peds) {
    if constexpr (requires { W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, false, false, false, nullptr); })
        return W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, false, false, false, nullptr);
    else if constexpr (requires { W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, false, nullptr); })
        return W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, false, nullptr);
    else if constexpr (requires { W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, nullptr); })
        return W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, nullptr);
    else if constexpr (requires { W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, false, false, nullptr); })
        return W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false, false, false, nullptr);
    else if constexpr (requires { W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false); })
        return W::ProcessVerticalLine(o, dist, cp, e, true, true, peds, true, false);
    else { static_assert(sizeof(W) == 0, "CWorld::ProcessVerticalLine: no known argument list matches this SDK"); return false; }
}
// v15.3.6: something attached to the player (a mod's weapon / effect / carried object, a grabbed ped ...) is not ground, whatever its collision says:
// the foot probe cast straight onto it and both feet stood on an "invisible object". Only physical entities (vehicle / ped / object) can be attached.
template <class E, class Phys = CPhysical> static bool MmHitAttachedT(E* e, const void* player) {      // both types dependent: a missing member drops out instead of erroring
    if constexpr (requires { e->m_nType; ((Phys*)e)->m_pAttachedTo; }) {
        const int ty = (int)e->m_nType;
        if (ty < 2 || ty > 4) return false;
        return mmcarry::ChainReaches<Phys>((Phys*)e, player);
    } else return false;
}
static bool MmHitAttachedToPlayer(CEntity* e) {
    if (!e || !g_castPed) return false;
    return MmHitAttachedT(e, (const void*)g_castPed);
}
static bool CastDown(float x, float y, float zTop, float zBottom, float& z, float& nx, float& ny, float& nz, void** outEnt = nullptr) {
    bool hit = false;
#ifdef MM_COLL
    bool old = g_castPed ? UsesColGet(g_castPed) : true;
#ifdef MM_CORPSE
    const bool castPeds = false;        // v14: a dead ped's collision model is the UPRIGHT capsule (ghost wall); corpses come from their bones (g_corpses)
#else
    const bool castPeds = !g_castNoPeds;
#endif
#else
    const bool castPeds = false;        // MM_COLL_NOPED: no self-hit possible, cars/objects only
#endif
    __try {
#ifdef MM_COLL
        if (g_castPed) UsesColSet(g_castPed, false);
#endif
        CColPoint cp;
        CEntity* e = nullptr;
        CVector o(x, y, zTop);
        hit = CallProcessVerticalLine(o, zBottom, cp, e, castPeds);
#ifdef MM_COLL
        for (int k = 0; k < 3 && hit && MmHitAttachedToPlayer(e); ++k) {      // v15.3.6: cast again below the thing that belongs to the player
            o.z = cp.m_vecPoint.z - 0.02f; e = nullptr;
            hit = (o.z > zBottom) && CallProcessVerticalLine(o, zBottom, cp, e, castPeds);
        }
#endif
        if (hit) { z = cp.m_vecPoint.z; nx = cp.m_vecNormal.x; ny = cp.m_vecNormal.y; nz = cp.m_vecNormal.z; if (outEnt) *outEnt = (void*)e; }
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        hit = false;
    }
#ifdef MM_COLL
    if (g_castPed) UsesColSet(g_castPed, old);
#endif
    return hit;
}
static bool GroundAt(float x, float y, float zProbe, float& out) {
    float nx, ny, nz;
    return CastDown(x, y, zProbe, zProbe - 3.0f, out, nx, ny, nz);
}
#else
static bool GroundAt(float x, float y, float zProbe, float& out) {
    bool ok = false;
    CEntity* e = nullptr;
    float z = CWorld::FindGroundZFor3DCoord(x, y, zProbe, &ok, &e);
    if (!ok) return false;
    out = z;
    return true;
}
#endif

// v13: is CJ crouching? Resolved at compile time against whatever this SDK declares (same technique as UsesColGet). When no known member
// exists the action gate is disabled (MmDuckKnown false) so a crouch can never be mistaken for a climb; the pose check still protects.
template <class P> static bool MmDuckKnown(P* p) {
    (void)p;
    if constexpr (requires { p->bIsDucking; }) return true;                  // v14: Plugin-SDK declares the ped flags as an anonymous struct
    else if constexpr (requires { p->m_nPedFlags.bIsDucking; }) return true;
    else if constexpr (requires { p->m_nFlags.bIsDucking; }) return true;
    else if constexpr (requires { p->m_bIsDucking; }) return true;
    else return false;
}
template <class P> static bool MmDucking(P* p) {
    if constexpr (requires { p->bIsDucking; }) return (bool)p->bIsDucking;
    else if constexpr (requires { p->m_nPedFlags.bIsDucking; }) return (bool)p->m_nPedFlags.bIsDucking;
    else if constexpr (requires { p->m_nFlags.bIsDucking; }) return (bool)p->m_nFlags.bIsDucking;
    else if constexpr (requires { p->m_bIsDucking; }) return (bool)p->m_bIsDucking;
    else return false;
}
template <class P> static bool MmDeadPlayer(P* p) {
    if constexpr (requires { p->m_fHealth; }) return p->m_fHealth <= 0.0f;
    else return false;
}

#ifdef MM_CORPSE
// ---- v14: dead bodies as ground ------------------------------------------------------------------------------------------------------
// Each frame the dead peds near CJ are turned into capsules from THEIR animated bones (world-space matrices, same layout as CJ's).
static mmleg::CorpseField g_corpses;
static int  g_corpseBodies = 0;
static bool g_corpseLogged = false;
template <class P> static bool MmPedDead(P* p) {
    if constexpr (requires { p->m_fHealth; }) return p->m_fHealth <= 0.0f;
    else return false;
}
template <class P> static float MmVehDist(P* p, float px, float py) {   // 99 when unknown (CVehicle not complete in this SDK build)
    if constexpr (requires { p->m_pVehicle->GetPosition().x; }) {
        if (!p->m_pVehicle) return 99.0f;
        auto& vp = p->m_pVehicle->GetPosition();
        return sqrtf((vp.x - px) * (vp.x - px) + (vp.y - py) * (vp.y - py));
    } else return 99.0f;
}
static int g_corpseRej[4] = { 0, 0, 0, 0 };
static bool g_lastHitCorpse = false;                 // v15.3.2: the last foot-probe hit was a dead body (soft surface rules in mm_footik.h)
static unsigned g_softHits = 0, g_probeCalls = 0;
static int g_corpseAnchored = 0, g_corpseRebuilt = 0, g_corpseCached = 0;
static bool MmGroundRootCb(void* c, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz);
// ground (map + vehicles + objects, no peds) under a body piece: the surface the body lies on
static bool MmCorpseGroundZ(void*, float x, float y, float zRef, float* z) {
    float nx, ny, nz;
    return MmGroundRootCb(0, x, y, zRef + 0.45f, zRef - 1.2f, z, &nx, &ny, &nz);
}
// A body that does not move keeps its capsules (and its ground anchoring) instead of recasting every frame.
struct CorpseCacheEnt { void* key; unsigned sig, built, frame; int anchored; mmleg::CorpseField f; };
static CorpseCacheEnt g_ccache[6];
static mmleg::CorpseField g_ctmp;
static void CorpseAddBody(void* key, unsigned sig, const mmleg::BoneSet& B) {
    CorpseCacheEnt* e = nullptr; CorpseCacheEnt* oldest = &g_ccache[0];
    for (int i = 0; i < 6; ++i) { if (g_ccache[i].key == key && key) e = &g_ccache[i]; if (g_ccache[i].frame < oldest->frame) oldest = &g_ccache[i]; }
    const mmleg::CorpseField* src;
    if (e && e->sig == sig && g_frame - e->built < 30u) { e->frame = g_frame; src = &e->f; g_corpseAnchored += e->anchored; ++g_corpseCached; }
    else {
        if (!e) e = oldest;
        g_ctmp.Clear();
        int an = mmleg::BuildCorpse(g_ctmp, B, g_cc, MmCorpseGroundZ, 0);
        e->key = key; e->sig = sig; e->built = e->frame = g_frame; e->anchored = an; e->f = g_ctmp;
        src = &e->f; g_corpseAnchored += an; ++g_corpseRebuilt;
    }
    for (int i = 0; i < src->n && g_corpses.n < mmleg::CorpseField::MAXC; ++i) g_corpses.c[g_corpses.n++] = src->c[i];
}
static bool g_corpseVehLogged = false, g_corpseVehRejLogged[4] = { false, false, false, false };
// v15: dead / lying bodies. A ped killed in or thrown out of a vehicle KEEPS its vehicle pointer: v14 skipped every ped with one, so exactly those
// corpses never counted as ground. The accept / reject rules live in mmleg::CorpseReject (unit-tested).
static bool CorpseBones(void* key, void* clump, float px, float py, bool dead, bool hasVeh, float vehDist) {
    __try {
        uintptr_t hier = GetHierAddr(clump);
        if (!hier) return false;
        int num = *(volatile int*)(hier + 4);
        float* mats = *(float* volatile*)(hier + 8);
        NodeInfoRaw* info = *(NodeInfoRaw* volatile*)(hier + 16);
        if (num < 8 || num > 64 || !mats || !info) return false;
        int idx[64];
        for (int i = 0; i < 64; ++i) idx[i] = -1;
        for (int i = 0; i < num; ++i) { int id = info[i].nodeId; if (id >= 0 && id < 64) idx[id] = i; }
        int pel = idx[1];
        if (pel < 0) return false;
        mmleg::Vec P = mmleg::V(mats[pel * 16 + 12], mats[pel * 16 + 13], mats[pel * 16 + 14]);
        int h6 = idx[6];
        float headDz = h6 >= 0 ? (mats[h6 * 16 + 14] - P.z) : (dead ? 0.0f : 1.0f);   // a living ped without a head bone is not 'lying'
        float off = sqrtf((P.x - px) * (P.x - px) + (P.y - py) * (P.y - py));
        int why = mmleg::CorpseReject(dead, hasVeh, off, headDz, vehDist);
        if (why != 0) {
            if (why < 4) ++g_corpseRej[why];
            if (hasVeh && why < 4 && !g_corpseVehRejLogged[why]) {
                g_corpseVehRejLogged[why] = true;
                Log("corpse: a ped with a vehicle pointer was NOT used as ground (reason %d: 1=stale matrices off=%.1f m, 2=alive and upright dz=%.2f, 3=still in its seat dist=%.1f m)", why, off, headDz, vehDist);
            }
            return false;
        }
        if (hasVeh && !g_corpseVehLogged) { g_corpseVehLogged = true; Log("corpse: using a body that still references a vehicle (killed in / thrown out of a car) as ground"); }
        // v15.3.2: bone positions by node id -> body model (elliptic torso, tapered limbs, anchored to the ground it lies on; mm_legmatch.h)
        mmleg::BoneSet B;
        unsigned sig = 2166136261u;
        static const int ids[] = { 1, 3, 4, 5, 6, 22, 23, 24, 25, 32, 33, 34, 35, 41, 42, 43, 44, 51, 52, 53, 54 };
        for (unsigned k = 0; k < sizeof(ids) / sizeof(ids[0]); ++k) {
            const int id = ids[k], bi = idx[id];
            if (bi < 0) continue;
            B.have[id] = true;
            B.p[id] = mmleg::V(mats[bi * 16 + 12], mats[bi * 16 + 13], mats[bi * 16 + 14]);
            sig = (sig ^ (unsigned)(int)floorf(B.p[id].x * 200.0f)) * 16777619u;
            sig = (sig ^ (unsigned)(int)floorf(B.p[id].y * 200.0f)) * 16777619u;
            sig = (sig ^ (unsigned)(int)floorf(B.p[id].z * 200.0f)) * 16777619u;
        }
        CorpseAddBody(key, sig, B);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
template <class Pool> static void CorpseScan(Pool* pool, CPed* player) {
    if constexpr (requires { pool->GetAt(0); pool->m_nSize; }) {
        CVector& pp = player->GetPosition();
        for (int i = 0; i < pool->m_nSize && g_corpses.n < mmleg::CorpseField::MAXC - 64; ++i) {
            CPed* o = (CPed*)pool->GetAt(i);
            if (!o || o == player || !o->m_pRwObject) continue;                 // v15: no longer "|| o->m_pVehicle" (see CorpseBones)
            // v15.3.6: a ped that is hidden (script / mod made it invisible) is not a body anyone can see lying there: as ground it was an invisible platform
            if constexpr (requires { o->m_bIsVisible; }) { if (!o->m_bIsVisible) continue; }
            // v15.3.3: a ped that is attached to something (carried / grabbed by another mod, hanging on the player) is not lying on the ground;
            // used as ground it was an invisible platform in the air next to CJ.
            if constexpr (requires { o->m_pAttachedTo; }) { if (o->m_pAttachedTo) continue; }
            CVector& op = o->GetPosition();
            if (fabsf(op.x - pp.x) > 6.0f || fabsf(op.y - pp.y) > 6.0f || fabsf(op.z - pp.z) > 3.5f) continue;
            if (CorpseBones((void*)o, (void*)o->m_pRwObject, op.x, op.y, MmPedDead(o), o->m_pVehicle != nullptr, MmVehDist(o, op.x, op.y))) ++g_corpseBodies;
        }
    }
}
static void CorpseCollect(CPed* player) {
    static mmleg::CorpseField prev; static int prevBodies = 0; static int holdFrames = 0;
    g_corpses.Clear(); g_corpseBodies = 0; g_corpseAnchored = 0;
    if (!g_fkWorldSpace || !player) return;
    CorpseScan(CPools::ms_pPedPool, player);
    // v14.1: a body that is missed for a few frames (matrices not refreshed, pool slot churn) must not make the feet drop through it
    if (g_corpseBodies == 0 && prevBodies > 0 && holdFrames < 15) { g_corpses = prev; g_corpseBodies = prevBodies; ++holdFrames; }
    else { holdFrames = 0; prev = g_corpses; prevBodies = g_corpseBodies; }
    if (g_corpseBodies > 0 && !g_corpseLogged) {
        g_corpseLogged = true;
        Log("corpse: sensing dead bodies from their bones (%d body near CJ now, %d capsules)", g_corpseBodies, g_corpses.n);
    }
}
#endif

// ---- v12: leg/foot matching + terrain IK adapter (all logic lives in mm_legmatch.h) ----------------------------------------------------
// Ground probe used by the controller: collision cast (map + vehicles + objects [+ peds]) when compiled with MM_COLL*, else the map-only fallback.
static bool MmGroundCb(void*, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) {
#if defined(MM_COLL) || defined(MM_COLL_NOPED)
    g_lastHitCorpse = false;
    float zz = 0.0f, a = 0.0f, b = 0.0f, c = 1.0f;
    void* hitEnt = nullptr;
    bool hit = CastDown(x, y, zTop, zBottom, zz, a, b, c, &hitEnt);
    if (hit && hitEnt && !g_castNoPeds && g_ik.haveG0 && zz - g_ik.g0 > 0.03f) MmNoteSurfEnt(hitEnt);   // v15.3.6: diagnostic for the "held up by a surface" log line
#ifdef MM_CORPSE
    if (!g_castNoPeds && g_corpses.n > 0) {        // feet see corpses, the root reference does not (a body does not carry CJ)
        float cz, cnx, cny, cnz;
        if (g_corpses.TopFoot(x, y, g_cc.footprint * g_ik.SizeScale(), zTop, zBottom, &cz, &cnx, &cny, &cnz) && (!hit || cz - g_cc.softSink > zz)) {
            // v15.3.3: dead flesh gives way under a foot, and the capsule envelope is a little fuller than the skin: the foot sinks softSink into
            // the body, but never below the surface the body lies on (that is what `zz` is when the cast found one).
            float sunk = cz - g_cc.softSink;
            if (hit && sunk < zz) sunk = zz;
            zz = sunk; a = cnx; b = cny; c = cnz; hit = true; g_lastHitCorpse = true; ++g_softHits;
        }
    }
#endif
    if (!hit) return false;
    *z = zz; *nx = a; *ny = b; *nz = c;
    return true;
#else
    float zz;
    if (!GroundAt(x, y, zTop, zz)) return false;
    *z = zz; *nx = 0.0f; *ny = 0.0f; *nz = 0.0f;       // nz <= 0: no surface normal, the controller derives the slope from its own samples
    return true;
#endif
}
static bool MmSoftCb(void*) { return g_lastHitCorpse; }   // v15.3.2: see FrameIn::isSoft
// v13: ground CJ physically stands on (map + vehicles + objects, no peds). Used for the root reference; the feet still see peds/corpses.
static bool MmGroundRootCb(void* c, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) {
#if defined(MM_COLL)
    g_castNoPeds = true;
    bool r = MmGroundCb(c, x, y, zTop, zBottom, z, nx, ny, nz);
    g_castNoPeds = false;
    return r;
#else
    return MmGroundCb(c, x, y, zTop, zBottom, z, nx, ny, nz);
#endif
}
// v15: ground height 0.5 m ahead / behind / right / left of CJ (map + vehicles + objects, no peds) for the slope lean
static bool MmSlopeProbe(CPlayerPed* ped, float* zAhead, float* zBehind, float* zRight, float* zLeft) {
    __try {
        CVector& pp = ped->GetPosition();
        CVector& pf = ped->GetForward();
        float l = sqrtf(pf.x * pf.x + pf.y * pf.y);
        if (l < 1e-4f) return false;
        float fx = pf.x / l, fy = pf.y / l, rx = fy, ry = -fx;
        const float d = 0.5f;
        const float ox[4] = { fx * d, -fx * d, rx * d, -rx * d }, oy[4] = { fy * d, -fy * d, ry * d, -ry * d };
        float zz[4];
        for (int i = 0; i < 4; ++i) {
            float z, nx, ny, nz;
            if (!MmGroundRootCb(0, pp.x + ox[i], pp.y + oy[i], pp.z + 0.5f, pp.z - 2.2f, &z, &nx, &ny, &nz)) return false;
            zz[i] = z;
        }
        *zAhead = zz[0]; *zBehind = zz[1]; *zRight = zz[2]; *zLeft = zz[3];
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
static unsigned g_legFrame = 0xFFFFFFFFu;

// 0 = ok; 1 no hierarchy; 2 bad counts; 3 bad tree; 4 leg bones missing; 5 skeleton not in world space; 6 memory fault; 7 implausible skeleton this frame
static int FootIkApply(CPed* ped, void* clump) {
    __try {
        HierView hv;
        int hc = GetLegRig(clump, hv);
        if (hc != 0) return hc;
        float* mats = hv.mats;
        const mmleg::Rig& rig = hv.rig;

#if defined(MM_COLL) || defined(MM_COLL_NOPED)
        g_castPed = ped;
#endif
        CVector& pp = ped->GetPosition();

        if (g_fkWorldSpace < 0) {
            mmleg::Vec P = mmleg::PosOf(mats, rig.pelvis);
            float dW = mmleg::Len(P - mmleg::V(pp.x, pp.y, pp.z)), dM = mmleg::Len(P);
            g_fkWorldSpace = (dW < dM) ? 1 : 0;
            Log("footik: bone matrices look like %s space (pelvis=%.2f,%.2f,%.2f ped=%.2f,%.2f,%.2f). leg lengths thigh=%.3f calf=%.3f",
                g_fkWorldSpace ? "WORLD" : "MODEL", P.x, P.y, P.z, pp.x, pp.y, pp.z,
                mmleg::Len(mmleg::PosOf(mats, rig.knee[0]) - mmleg::PosOf(mats, rig.hip[0])), mmleg::Len(mmleg::PosOf(mats, rig.ankle[0]) - mmleg::PosOf(mats, rig.knee[0])));
            if (!g_fkWorldSpace) Log("footik: MODEL-space skeletons are not supported by the foot IK; it stays off. Send this line.");
        }
        if (!g_fkWorldSpace) return 5;

        if (g_legFrame != g_frame) {                        // once per game frame, on the freshly ANIMATED pose
            g_legFrame = g_frame;
            mmik::FrameIn in;
            in.dt = g_frameDt;
            in.rootPos = mmleg::V(pp.x, pp.y, pp.z);
            in.rootSpeed = sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y) * g2.mmSpeedScale;
            in.allowed = g_fkAllowed && !MmInVehicle(ped) && g_ik.cfg.enabled;
            in.noCalib = MmDucking(ped);                    // a crouching foot is not a flat standing foot: do not learn the rig constants from it
#ifdef MM_CORPSE
            CorpseCollect(ped);                             // v15.3.2: dead bodies as they are drawn THIS frame (v14 / v15 used last frame's skeletons, from the game tick)
            in.isSoft = MmSoftCb;
#endif
            in.ground = MmGroundCb;
            in.gctx = 0;
            in.groundRoot = MmGroundRootCb;
            mmik::SnapLegs(g_legSnap, mats, rig);           // v14.2: remember the animated legs before anything touches them (swing-leg guard)
            g_legSnapFrame = g_frame;
            if (g_ik.Update(mats, rig, in) != 0) return 7;
            g_fkActive = g_ik.active;
            if (const char* lg = g_ik.TakeLog()) Log("%s", lg);
            if (const char* sl = g_ik.TakeSizeLog()) Log("%s", sl);      // v15.3.5: oversized skeleton detected / gone (Hulk skins)
            if (const char* fl = g_ik.TakeFloorLog()) { Log("%s", fl); MmLogSurfEnts(); }   // v15.3.6: both feet held up by a surface for a while
            {   // say WHY the foot IK is off, once per reason (so a missing effect in a screenshot can be explained from the log)
                static bool seen[16];
                int r = g_ik.offReason;
                if (r > 0 && r < 16 && !seen[r]) { seen[r] = true; Log("footik: first time the foot IK was gated: %s", mmik::FootIK::ReasonName(r)); }
            }
            if (g.debug && (g_frame % (unsigned)g.logIntervalFrames) == 0) {
                char buf[640];
                g_ik.Describe(buf, sizeof buf);
                Log("%s", buf);
            }
        }
        return g_ik.Apply(mats, rig);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        return 6;
    }
}

static void FootIkRender(CPed* ped, void* clump) {
    if (g_fkBroken || !g2.footEnabled) return;
    int rc = FootIkApply(ped, clump);
    if (rc == 0 || rc == 5) { g_fkFails = 0; return; }
    if (rc == 7) { g_fkFails = 0; return; }                 // implausible skeleton this frame (cut-scene model etc.): just skip
    Log("footik: FAIL code=%d (1=no hierarchy 2=bad counts 3=bad tree 4=leg bones missing 6=memory fault)", rc);
    if (++g_fkFails >= 3) {
        g_fkBroken = true;
        Log("footik: DISABLED after 3 consecutive failures. Send the 'footik:' lines to the developer.");
    }
}

// ----------------------------------------------------------------------------
// STAGE 4 runtime (shadow mode): trajectory query against MotionMatching.mmdb
// ----------------------------------------------------------------------------
// ---- Turn in place: the game snaps CJ's heading; the MODEL is rotated back by the same angle and
// eases to the real heading (smooth pivot instead of a snap). Only at low speed, never in vehicles.
static bool GameWindowFocused();
static bool  g_tipValid = false;
static float g_tipPrev  = 0.0f;
static void UpdateVisYaw(CPlayerPed* ped, bool airborne) {
    CVector& fw = ped->GetForward();
    float hd = atan2f(-fw.x, fw.y);
    float sp = sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y) * 50.0f;
    float sdt = g_frameDt > 0.05f ? 0.05f : g_frameDt;
    {   // aiming / shooting / fighting: the heading follows the mouse exactly, so the UPPER body never lags (see g_visAim below)
        bool mouse = GameWindowFocused() && (((GetAsyncKeyState(VK_RBUTTON) | GetAsyncKeyState(VK_LBUTTON)) & 0x8000) != 0);
        if (mouse) g_aimLatch = 0.5f; else g_aimLatch -= sdt;
        g_aiming = g_aimLatch > 0.0f;
    }
    const bool inVeh = MmInVehicle(ped);
    static bool s_prevInVeh = false;
    if (g9.vehicleFix && inVeh && !s_prevInVeh) {   // v15.2: a new vehicle trip starts from a clean slate (a verdict reached during an exit animation must not outlive it)
        g_tcRotUseless = false; g_tcUselessFrames = 0;
    }
    s_prevInVeh = inVeh;
    // heading change of this frame; the history is not kept while in a vehicle, so the first frame after getting out cannot produce a jump
    float deg = 0.0f;
    if (g_tipValid) {
        float dth = hd - g_tipPrev;
        while (dth >  3.14159265f) dth -= 6.2831853f;
        while (dth < -3.14159265f) dth += 6.2831853f;
        deg = dth * 57.29578f;
    }
    g_tipPrev = hd; g_tipValid = !inVeh;
    g_visOmegaDeg += ((g_frameDt > 0.0005f ? deg / g_frameDt : 0.0f) - g_visOmegaDeg) * (1.0f - expf(-sdt / 0.08f));

    // the in-air rule: v15 = never. v15.2 with [Airborne] Enabled=1: a jump / fall that still carries horizontal speed keeps the moving-turn effect.
    const bool airBlock = airborne && !(g9.airMM && sp >= g5.maxSpeed);
    const bool movingAllowed = g8.moving && g8.steer;
    int mode = mmleg::tip::MODE_NORMAL;
    if (!g5.enabled || inVeh || airBlock || g_carry.SuppressTurnLag()) mode = mmleg::tip::MODE_OFF;   // v15.3.4: carrying -> the model follows the heading at once (no whole-body yaw lag, no turn clip)
    else if (g_aiming) mode = g9.aimIdle ? mmleg::tip::MODE_AIM_IDLE : mmleg::tip::MODE_OFF;

    g_tipState.lag = g_visYaw;
    if (g9.gradualTurn) {
        if (g_tcActive && mode == mmleg::tip::MODE_NORMAL) {     // v11: unwind in step with the clip
            mmleg::tip::Accumulate(g_tipState, g_tipCfg, deg, sp, mode, movingAllowed, sdt);
            g_tipState.lag = ClampF(g_tipState.lag, -g5.maxAngle, g5.maxAngle);
            g_tipState.lag = SlewTo(g_tipState.lag, 0.0f, 0.02f, g_tcRate, sdt);
        } else {
            mmleg::tip::Step(g_tipState, g_tipCfg, g8.c, deg, sp, mode, movingAllowed, sdt);
        }
    } else {                                                      // v15 rules (A/B comparison, [TurnInPlace] GradualTurn=0)
        const bool off = mode != mmleg::tip::MODE_NORMAL;
        if (g_tcActive && !off) {
            const bool movingOk = movingAllowed && sp >= g5.maxSpeed;
            if ((sp < g5.maxSpeed || movingOk) && fabsf(deg) < 90.0f) g_tipState.lag -= deg;
            g_tipState.lag = ClampF(g_tipState.lag, -g5.maxAngle, g5.maxAngle);
            g_tipState.lag = SlewTo(g_tipState.lag, 0.0f, 0.02f, g_tcRate, sdt);
        } else {
            mmleg::tip::StepLegacy(g_tipState, g_tipCfg, g8.c, deg, sp, off, movingAllowed, sdt);
        }
    }
    g_visYaw = g_tipState.lag;
    // aiming standing still: the legs / hips pivot, the upper body stays exactly on the aim (the weight is smoothed so starting / ending an aim never pops)
    g_visAim = SlewTo(g_visAim, mode == mmleg::tip::MODE_AIM_IDLE ? 1.0f : 0.0f, 0.12f, 4.0f, sdt);
}
static bool PelvisCopy(void* clump, float* out16) {
    __try {
        uintptr_t hier = GetHierAddr(clump);
        if (!hier) return false;
        int num = *(volatile int*)(hier + 4);
        float* mats = *(float* volatile*)(hier + 8);
        NodeInfoRaw* info = *(NodeInfoRaw* volatile*)(hier + 16);
        if (num < 8 || num > 64 || !mats || !info) return false;
        int pel = FindNodeIdx(info, num, 1);
        if (pel < 0) return false;
        memcpy(out16, mats + pel * 16, 64);
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
// v11: 'lead' = share of the rotation the upper body gets ahead of the legs (anticipation);
//      'pivot' (0..1) = how far the rotation centre moves from the pelvis to the PLANTED ankle (the foot on the
//      side we turn towards), so that foot pivots on the spot instead of sweeping around the hips.
static bool VisYawApply(void* clump, float deg, float lead, float pivot) {
    __try {
        uintptr_t hier = GetHierAddr(clump);
        if (!hier) return false;
        int num = *(volatile int*)(hier + 4);
        float* mats = *(float* volatile*)(hier + 8);
        NodeInfoRaw* info = *(NodeInfoRaw* volatile*)(hier + 16);
        if (num < 8 || num > 64 || !mats || !info) return false;
        int pel = FindNodeIdx(info, num, 1);
        if (pel < 0) return false;
        bool sel[64];
        for (int i = 0; i < num; ++i) sel[i] = true;
        const float* pm = mats + pel * 16;
        float cx = pm[12], cy = pm[13], cz = pm[14];
        if (pivot > 0.001f) {
            int ank = FindNodeIdx(info, num, deg > 0.0f ? 53 : 43);   // 53 = right foot, 43 = left foot
            if (ank >= 0) {
                const float* am = mats + ank * 16;
                cx += (am[12] - cx) * pivot; cy += (am[13] - cy) * pivot; cz += (am[14] - cz) * pivot;
            }
        }
        float px = pm[12], py = pm[13], pz = pm[14];     // pelvis position before the rotation (upper-body centre)
        RotZAbout(mats, sel, num, cx, cy, cz, deg);
        int parent[64];
        if (lead > 0.01f && BuildParents(info, num, parent)) {   // torso/head/arms lead into the turn
            int sp3 = FindNodeIdx(info, num, 3);
            if (sp3 >= 0) {
                bool sub[64];
                SubtreeOf(parent, num, sp3, sub);
                const float* pm2 = mats + pel * 16;              // pelvis AFTER the rotation
                (void)px; (void)py; (void)pz;
                RotZAbout(mats, sub, num, pm2[12], pm2[13], pm2[14], -deg * lead);
            }
        }
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
// v11: closed-loop measurement of the yaw a playing turn clip adds to the skeleton. Called on the RAW matrices
// (before lean / IK / our own rotation). W = R0^T * R is the world yaw between the pose when the clip began and
// now (row-vector convention, same as RotZAbout). This is what lets us place the procedural rotation so that
// display = clip rotation + procedural remainder, whatever the clip's root rotation really does.
static float g_tcBase[16];
static bool  g_tcBaseValid = false;
static void TurnClipMeasure(void* clump) {
    if (!g_tcActive) { g_tcBaseValid = false; g_tcRot = 0.0f; return; }
    float cur[16];
    if (!PelvisCopy(clump, cur)) return;
    if (!g_tcBaseValid) { memcpy(g_tcBase, cur, 64); g_tcBaseValid = true; g_tcRot = 0.0f; return; }
    float w00 = 0.0f, w01 = 0.0f;
    for (int k = 0; k < 3; ++k) { w00 += g_tcBase[k * 4] * cur[k * 4]; w01 += g_tcBase[k * 4] * cur[k * 4 + 1]; }
    g_tcRot = atan2f(w01, w00) * 57.29578f;
}
static float g_masterSig[16];
static bool  g_masterValid = false;

static mmdb::Database g_mm;
static int   g_mmClip = -1;
static float g_mmFrameF = 0.0f;
static float g_mmCost = 0.0f;
static int   g_mmSwitches = 0;
static float g_mmPrevHeading = 0.0f, g_mmOmega = 0.0f;
static bool  g_mmHeadingValid = false;

static void Stage4Update(CPlayerPed* ped, bool airborne) {
    if (!g2.mmEnabled || !g_mm.loaded) return;
    CVector& f = ped->GetForward();
    float heading = atan2f(-f.x, f.y);                       // CCW positive, 0 = facing +Y
    const float dt = g_frameDt;
    if (g_mmHeadingValid && dt > 0.0005f) {
        float dth = heading - g_mmPrevHeading;
        while (dth >  3.14159265f) dth -= 6.2831853f;
        while (dth < -3.14159265f) dth += 6.2831853f;
        float raw = ClampF(dth / dt, -8.0f, 8.0f);
        g_mmOmega += (raw - g_mmOmega) * (1.0f - expf(-dt / 0.08f));
    }
    g_mmPrevHeading = heading; g_mmHeadingValid = true;

    // advance the notional playback position of the currently selected clip
    if (g_mmClip >= 0) {
        const mmdb::ClipInfo& c = g_mm.clips[g_mmClip];
        g_mmFrameF += dt * g_mm.sampleRate;
        if (g_mmFrameF >= (float)c.frameCount) {
            if (c.looping) g_mmFrameF = fmodf(g_mmFrameF, (float)c.frameCount);
            else           g_mmFrameF = (float)c.frameCount - 1.0f;
        }
    }
    if (airborne || (g_frame % (unsigned)g2.mmInterval) != 0) return;

    float vx = ped->m_vecMoveSpeed.x * g2.mmSpeedScale, vy = ped->m_vecMoveSpeed.y * g2.mmSpeedScale;
    float vr = vx * f.y - vy * f.x;                           // component along right = (f.y, -f.x)
    float vf = vx * f.x + vy * f.y;
    float q[mmdb::FEAT_DIM];
    mmdb::BuildTrajectoryQuery(vr, vf, g_mmOmega, q);
    mmdb::Match m;
    if (!g_mm.Query(q, g_mmClip, (int)g_mmFrameF, g2.mmPenalty, m)) return;
    g_mmCost = m.cost;
    if (m.clip != g_mmClip) {
        ++g_mmSwitches;
        if (g_mmSwitches <= 200)
            Log("stage4 shadow: would play '%s' @%.2fs (cost %.3f) for vel(right=%.2f fwd=%.2f m/s) turn=%.2f rad/s",
                g_mm.clips[m.clip].name, m.time, m.cost, vr, vf, g_mmOmega);
        g_mmClip = m.clip;
        g_mmFrameF = (float)m.frame;
    } else if (abs(m.frame - (int)g_mmFrameF) > 6) {
        g_mmFrameF = (float)m.frame;
    }
}

#ifdef MM_PLAYBACK
// ----------------------------------------------------------------------------
// STAGE 4 playback v1 (EXPERIMENTAL, [Playback] Enabled=0 by default; INI only):
// plays WALK_start / Run_stop from the game's own ped.ifp block as a short PARTIAL overlay on top of
// the vanilla locomotion, with the weight driven by an envelope (fade in, hold, fade out). Translation is
// frozen so the game keeps full control of CJ's position. Rule-triggered from the speed history;
// the database query remains shadow-only. Turns are NOT played (their root rotation would fight the
// game's own heading). Everything is wrapped in __try and self-disables on a fault.
// ----------------------------------------------------------------------------
static bool  g_plInit = false, g_plBroken = false;
static CAnimBlendHierarchy *g_hStart = nullptr, *g_hStop = nullptr, *g_hTurnL = nullptr, *g_hTurnR = nullptr;
static CAnimBlendHierarchy *g_plHier = nullptr;
static float g_plT = 0.0f, g_plDur = 0.0f, g_plCool = 0.0f, g_plPrevSp = 0.0f, g_plIdleT = 0.0f, g_plPeak = 0.0f;
static int   g_plCount = 0;
static CAnimBlendAssociation** g_plList = nullptr;
static int   g_plN = 0;

static CAnimBlendAssociation* PlFind(CAnimBlendAssociation** list, int n, CAnimBlendHierarchy* h) {
    for (int i = 0; i < n; ++i) if (list[i] && list[i]->m_pHierarchy == h) return list[i];
    return nullptr;
}
static void PlStart(CPlayerPed* ped, CAnimBlendHierarchy* h, float dur, const char* name, float sp) {
    // The game already uses some of these clips itself (its own start / stop). Never touch those.
    if (PlFind(g_plList, g_plN, h)) { g_plCool = 0.3f; return; }
    CAnimBlendAssociation* a = CAnimManager::BlendAnimation((RpClump*)ped->m_pRwObject, h,
        ANIMATION_PARTIAL | ANIMATION_UNLOCK_LAST_FRAME | ANIMATION_FREEZE_TRANSLATION, 8.0f);
    if (!a) { Log("playback: BlendAnimation returned null for %s", name); return; }
    if (!a->m_bPartial) { Log("playback: '%s' returned a game-owned animation (flags=0x%X), left untouched", name, (unsigned)a->m_nFlags); g_plCool = 1.0f; return; }
    a->m_fBlendAmount = 0.0f; a->m_fBlendDelta = 0.0f; a->m_fSpeed = 1.0f;
    g_plHier = h; g_plT = 0.0f; g_plDur = dur;
    if (++g_plCount <= 60) Log("playback: started '%s' (speed %.2f m/s) flags=0x%X", name, sp, (unsigned)a->m_nFlags);
}
static void PlaybackInner(CPlayerPed* ped, CAnimBlendAssociation** list, int n, bool airborne) {
    if (!g_plInit) {
        g_plInit = true;
        CAnimBlock* blk = CAnimManager::GetAnimationBlock("ped");
        if (blk) { g_hStart = CAnimManager::GetAnimation("WALK_start", blk); g_hStop = CAnimManager::GetAnimation("Run_stop", blk);
                     g_hTurnL = CAnimManager::GetAnimation("Turn_L", blk); g_hTurnR = CAnimManager::GetAnimation("Turn_R", blk); }
        Log("playback: ped block=%p WALK_start=%p Run_stop=%p", (void*)blk, (void*)g_hStart, (void*)g_hStop);
        if (!g_hStart && !g_hStop && !g_hTurnL && !g_hTurnR) { g_plBroken = true; Log("playback: clips not found, playback disabled"); }
        return;
    }
    g_plList = list; g_plN = n;
    const float dt = g_frameDt;
    float sp = sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y) * 50.0f;
    g_plCool -= dt;
    bool busy = MmInVehicle(ped) || airborne || g_aiming;
    if (g_plHier) {
        g_plT += dt;
        CAnimBlendAssociation* a = PlFind(list, n, g_plHier);
        if (!a) g_plHier = nullptr;
        else if (busy || g_plT >= g_plDur || g_plT > 1.5f) {
            a->m_fBlendDelta = -8.0f; g_plHier = nullptr; g_plCool = g4.cooldown;
        } else {
            float in  = Smooth01(g_plT / g4.fadeIn);
            float out = Smooth01((g_plDur - g_plT) / g4.fadeOut);
            a->m_fBlendAmount = g4.maxWeight * in * out;
            a->m_fBlendDelta = 0.0f;
        }
    } else if (!busy && g_plCool <= 0.0f) {
        if (g4.useStop && g_hStop && g_plPeak > 4.5f && sp < 1.8f && g_plPrevSp >= 1.8f)
            PlStart(ped, g_hStop, 0.87f, "Run_stop", sp);
        else if (g4.useStart && g_hStart && g_plIdleT > 0.35f && sp > 0.8f)
            PlStart(ped, g_hStart, 0.27f, "WALK_start", sp);
        else if (g4.useTurn && !g6.enabled && g_hTurnL && g_hTurnR && sp < 0.4f && fabsf(g_visYaw) > 25.0f)
            PlStart(ped, g_visYaw < 0.0f ? g_hTurnL : g_hTurnR, 0.8f, g_visYaw < 0.0f ? "Turn_L" : "Turn_R", sp);
    }
    if (sp < 0.3f) g_plIdleT += dt; else g_plIdleT = 0.0f;
    g_plPeak = fmaxf(sp, g_plPeak - 6.0f * dt);
    g_plPrevSp = sp;
}
static bool GameWindowFocused();
static void PlaybackUpdate(CPlayerPed* ped, CAnimBlendAssociation** list, int n, bool airborne) {
    if (!g4.enabled || g_plBroken) return;
    __try { PlaybackInner(ped, list, n, airborne); }
    __except (EXCEPTION_EXECUTE_HANDLER) { g_plBroken = true; Log("playback: FAULT, playback disabled"); }
}

// ----------------------------------------------------------------------------
// v11 TURN CLIPS: real animation-database query + playback of the selected turn clip.
//   * The clip is chosen by mmdb::Database::QueryTurn from the heading change still needed (-g_visYaw).
//     Candidates are whatever the database holds as non-looping, large-yaw, low-travel clips, so adding custom
//     45/90/180 IFP clips and rebuilding the database (tools/ifp_to_mmdb.py) makes them selectable with no code change.
//   * 360 deg = the planner runs again as soon as one clip ends and the remaining lag is still >= MinAngleDeg.
//   * If no clip fits (e.g. 100 deg with only a 180 clip), or the clip is missing, the existing procedural
//     pivot (visual model rotation + foot pivot) does the turn.
//   * Closed loop: TurnClipMeasure() measures how much the clip really rotates the skeleton, and the procedural
//     rotation only supplies the remainder. If the clip never rotates the skeleton the feature switches itself
//     off (logged) and the procedural pivot is used from then on.
// ----------------------------------------------------------------------------
static CAnimBlendHierarchy* g_tcHier = nullptr;
static float g_tcT = 0.0f, g_tcDur = 0.0f, g_tcCool = 0.0f, g_tcLag0 = 0.0f, g_tcPeakRot = 0.0f;
static bool  g_tcBroken = false, g_tcReverse = false;
static int   g_tcCount = 0, g_tcClipIdx = -1;
static unsigned g_tcStartTick = 0;
static bool  g_tcMissing[64];

static void TurnClipStop(CAnimBlendAssociation** list, int n, bool fast) {
    if (g_tcHier) {
        CAnimBlendAssociation* a = PlFind(list, n, g_tcHier);
        if (a) a->m_fBlendDelta = fast ? -8.0f : -4.0f;
    }
    g_tcHier = nullptr; g_tcActive = false;
}

#ifdef MM_SAFETYHOOK
// Out-of-line call through the SDK wrapper; mm_hooks.cpp decodes this function with Zydis to find the game address.
__declspec(noinline) static void* MmProbeBlend(RpClump* c, CAnimBlendHierarchy* h) {
    return (void*)CAnimManager::BlendAnimation(c, h, 0, 1.0f);
}
#endif
static void TurnClipInner(CPlayerPed* ped, CAnimBlendAssociation** list, int n, bool airborne) {
    const float dt = g_frameDt;
    g_tcCool -= dt;
#ifdef MM_SAFETYHOOK
    mmhook::g_playerClump = (void*)ped->m_pRwObject;
    mmhook::g_tick = g_frame;
    if (g6.hookEnabled) mmhook::Install(Log, (const void*)&MmProbeBlend);
#endif
    float sp = sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y) * 50.0f;
    bool busy = MmInVehicle(ped) || airborne || g_aiming || sp > 0.6f;

    if (g_tcHier) {
        g_tcT += dt;
        CAnimBlendAssociation* a = PlFind(list, n, g_tcHier);
        bool abort = busy || !a || g_tcT > g_tcDur + 0.4f;
        const char* why = busy ? "busy/moving" : (!a ? "association vanished" : "timeout");
#ifdef MM_SAFETYHOOK
        if (!abort && g_frame != g_tcStartTick && mmhook::GameBlendedRecently(1)) { abort = true; why = "game started its own animation"; }
#endif
        if (!abort) {
            if (fabsf(g_tcRot) > g_tcPeakRot) g_tcPeakRot = fabsf(g_tcRot);
            // the clip is supposed to rotate CJ; if after ~half its length it has not, it is not a usable turn clip
            if (g_tcT > 0.5f * g_tcDur && g_tcPeakRot < 8.0f && fabsf(g_tcLag0) > 100.0f) {
                if (++g_tcUselessFrames > 8) {
                    g_tcRotUseless = true; abort = true; why = "clip does not rotate the skeleton";
                    Log("turnclip: '%s' rotated the pelvis by only %.1f deg -> clip turns DISABLED, procedural pivot only. "
                        "(Expected ~%.0f deg. Its root rotation may be baked out or use another bone.)",
                        g_mm.clips[g_tcClipIdx].name, g_tcPeakRot, g_mm.turns.empty() ? 0.0f : fabsf(g_tcLag0));
                }
            }
        }
        if (abort) {
            if (g_tcCount <= 80) Log("turnclip: stopped '%s' (%s) t=%.2f measuredRot=%.1f visYaw=%.1f", g_mm.clips[g_tcClipIdx].name, why, g_tcT, g_tcRot, g_visYaw);
            TurnClipStop(list, n, true); g_tcCool = 0.15f;
        } else {
            float in  = Smooth01(g_tcT / 0.08f);
            float out = Smooth01((g_tcDur - g_tcT) / g6.fadeOut);
            a->m_fBlendAmount = g6.weight * in * out;
            a->m_fBlendDelta = 0.0f;
            if (g_tcT >= g_tcDur) TurnClipStop(list, n, false);   // chain: the next frame plans again if lag remains
            if (!g_tcHier) g_tcCool = 0.0f;
        }
        return;
    }
    g_tcActive = false;
    if (busy || g_tcCool > 0.0f || g_tcRotUseless || g_tcBroken) return;

    float needed = -g_visYaw;                           // heading change still to be performed (deg, CCW +)
    if (fabsf(needed) < g6.minAngleDeg) return;
    if (g9.gradualTurn && fabsf(g_visOmegaDeg) > g9.clipMaxOmega) return;   // v15.2: a key is still held / the heading still turns: a clip started now would fight it (snap)
    int clip = -1; bool rev = false; float eff = 0.0f;
    if (!g_mm.QueryTurn(needed * 0.01745329f, g6.allowReverse != 0, g6.tolDeg * 0.01745329f, clip, rev, eff)) return;
    if (clip < 0 || clip >= 64 || g_tcMissing[clip]) return;
    CAnimBlock* blk = CAnimManager::GetAnimationBlock(g6.block);
    CAnimBlendHierarchy* h = blk ? CAnimManager::GetAnimation(g_mm.clips[clip].name, blk) : nullptr;
    if (!h) {
        g_tcMissing[clip] = true;
        Log("turnclip: database clip '%s' is not in animation block '%s' -> cannot play it (add it to that IFP, see ROADMAP)", g_mm.clips[clip].name, g6.block);
        return;
    }
    if (PlFind(list, n, h)) { g_tcCool = 0.3f; return; }          // the game is already playing it: leave it alone
#ifdef MM_SAFETYHOOK
    unsigned seenBefore = mmhook::g_ownSeen;
    mmhook::g_inOwnBlend = true;
#endif
    CAnimBlendAssociation* a = CAnimManager::BlendAnimation((RpClump*)ped->m_pRwObject, h,
        ANIMATION_PARTIAL | (rev ? 0 : ANIMATION_UNLOCK_LAST_FRAME) | ANIMATION_FREEZE_TRANSLATION, 8.0f);
#ifdef MM_SAFETYHOOK
    mmhook::g_inOwnBlend = false;
    mmhook::VerifyAfterOwnCall(seenBefore);
#endif
    if (!a) { Log("turnclip: BlendAnimation returned null for '%s'", g_mm.clips[clip].name); g_tcCool = 1.0f; return; }
    if (!a->m_bPartial) { Log("turnclip: '%s' is game-owned (flags 0x%X), left untouched", g_mm.clips[clip].name, (unsigned)a->m_nFlags); g_tcCool = 1.0f; return; }
    float dur = g_mm.clips[clip].duration;
    a->m_fBlendAmount = 0.0f; a->m_fBlendDelta = 0.0f;
    if (rev) { a->m_fSpeed = -1.0f; a->m_fCurrentTime = dur; } else a->m_fSpeed = 1.0f;
    g_tcHier = h; g_tcT = 0.0f; g_tcDur = dur; g_tcLag0 = g_visYaw; g_tcPeakRot = 0.0f; g_tcUselessFrames = 0;
    g_tcReverse = rev; g_tcClipIdx = clip; g_tcStartTick = g_frame;
    g_tcRate = fabsf(eff * 57.29578f) / dur;           // unwind the visual lag by the clip's own angle over the clip's length
    g_tcActive = true; g_tcBaseValid = false;
    if (++g_tcCount <= 80)
        Log("turnclip: QUERY needed=%.0f deg -> '%s' (clip yaw %.0f deg, %.2fs%s); lag was %.0f", needed, g_mm.clips[clip].name, eff * 57.29578f, dur, rev ? ", REVERSED" : "", g_visYaw);
}
static void TurnClipUpdate(CPlayerPed* ped, CAnimBlendAssociation** list, int n, bool airborne) {
    if (!g6.enabled || g_tcBroken || !g_mm.loaded) { g_tcActive = false; return; }
    if (g_mm.turns.empty()) {
        static bool said = false;
        if (!said) { said = true; Log("turnclip: database has NO turn-in-place clip candidate -> procedural pivot only"); }
        g_tcActive = false; return;
    }
    __try { TurnClipInner(ped, list, n, airborne); }
    __except (EXCEPTION_EXECUTE_HANDLER) { g_tcBroken = true; g_tcActive = false; Log("turnclip: FAULT, clip turns disabled"); }
}
#endif // MM_PLAYBACK

static void DumpStage34() {
    {
        char buf[640];
        g_ik.Describe(buf, sizeof buf);
        Log("%s", buf);
    }
#ifdef MM_CORPSE
    Log("corpse v15.3.2: model=%d bodies=%d capsules=%d anchored pieces=%d (rebuilt %d, cached %d this frame) | foot-probe hits on bodies so far=%u | chest %.3f x %.3f footprint %.3f lift %.3f thickness x%.2f soft sink %.3f",
        g_cc.model, g_corpseBodies, g_corpses.n, g_corpseAnchored, g_corpseRebuilt, g_corpseCached, g_softHits, g_cc.chestHW, g_cc.chestHD, g_cc.footprint, g_cc.lift, g_cc.bodyScale, g_cc.softSink);
    g_corpseRebuilt = g_corpseCached = 0;
#endif
    Log("footik: enabled=%d broken=%d active=%d space=%s", g2.footEnabled, (int)g_fkBroken, (int)g_fkActive,
        g_fkWorldSpace < 0 ? "unknown" : (g_fkWorldSpace ? "world" : "model"));
    if (g_mm.loaded)
        Log("stage4: db clips=%u frames=%u current=%s switches=%d lastCost=%.3f omega=%.2f",
            (unsigned)g_mm.clips.size(), g_mm.numFrames,
            g_mmClip >= 0 ? g_mm.clips[g_mmClip].name : "-", g_mmSwitches, g_mmCost, g_mmOmega);
    else
        Log("stage4: no database loaded (%s)", g2.mmPath);
}
#endif // MM_PEDMATH

#ifdef MM_PEDMATH
// v14: whole-body lean from the feet + hip lead + sprint crouch (maths + IK in mm_legmatch.h, tested offline). Runs after the terrain IK.
static int PostureApply(CPed* ped, void* clump, float rollDeg, float pitchDeg, float hipYawDeg, float drop) {
    __try {
        HierView hv;
        int hc = GetLegRig(clump, hv);
        if (hc != 0) return hc;
        mmik::Posture po;
        po.rollDeg = rollDeg; po.pitchDeg = pitchDeg; po.hipYawDeg = hipYawDeg; po.drop = drop; po.pivotHeight = g7.pivot;
        for (int f = 0; f < 2; ++f) {
            po.plant[f] = g_ik.PlantW(f);
            po.minZ[f] = g_ik.MinZ(f);
            po.hingeOk[f] = g_ik.HingeFor(hv.mats, hv.rig, f, &po.hinge[f]);
        }
        po.swingTilt = g7.swingTilt;
        CVector& pf = ped->GetForward();
        return mmik::ApplyPosture(hv.mats, hv.rig, po, mmleg::V(pf.x, pf.y, 0.0f), g_ik.FootHeight()) == 0 ? 0 : 5;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return 6; }
}

// v14.2: last step of the chain: swinging legs get their animated shape back (see mm_footik.h RestoreSwingLegs)
static void SwingRestoreApply(void* clump) {
    if (g_fkBroken || !g2.footEnabled || !g7.swingGuard || g_legSnapFrame != g_frame || !g_legSnap.valid) return;
    __try {
        HierView hv;
        if (GetLegRig(clump, hv) != 0) return;
        float mz[2] = { g_ik.MinZ(0), g_ik.MinZ(1) };
        float keep[2] = { g_ik.SwingKeep(0, g7.swingTilt), g_ik.SwingKeep(1, g7.swingTilt) };
        int t = mmik::RestoreSwingLegs(hv.mats, hv.rig, g_legSnap, keep, mz, g_ik.SizeScale());   // v15.3.5: lift limit x size (1.0 for normal peds)
        if (t > 0 && g_guardLogged == 0) { g_guardLogged = 1; Log("footik: swing-leg guard active (swinging legs keep their animated shape while the foot is high above the ground)"); }
    } __except (EXCEPTION_EXECUTE_HANDLER) { }
}

// The same pose drawn twice (shadow / reflection passes, a frame the game did not re-animate) must not be processed twice: compare pelvis + both
// ankles with what the whole chain left last time.
static bool PoseIsOurOutput(void* clump) {
    __try {
        HierView hv;
        if (GetLegRig(clump, hv) != 0) return false;
        if (!g_fkPoseSigValid) return false;
        return memcmp(hv.mats + hv.rig.pelvis * 16, g_fkPoseSig, 64) == 0 && memcmp(hv.mats + hv.rig.ankle[0] * 16, g_fkPoseSig + 16, 64) == 0 &&
               memcmp(hv.mats + hv.rig.ankle[1] * 16, g_fkPoseSig + 32, 64) == 0;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}
static void StorePoseSig(void* clump) {
    __try {
        HierView hv;
        if (GetLegRig(clump, hv) != 0) return;
        memcpy(g_fkPoseSig, hv.mats + hv.rig.pelvis * 16, 64); memcpy(g_fkPoseSig + 16, hv.mats + hv.rig.ankle[0] * 16, 64); memcpy(g_fkPoseSig + 32, hv.mats + hv.rig.ankle[1] * 16, 64);
        g_fkPoseSigValid = true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { }
}

#endif // MM_PEDMATH

static void OnPedRenderLeanPart(CPed* ped, void* clump) {
    if (g_leanBroken || !g.leanEnabled) return;
    // v15.3 [AnimDisable]: the lean values fade out (FadeTime) while a listed animation plays and are applied again as soon as it ends.
    // KeepMouseTilt=1 only fades the movement lean (roll / pitch / sprint drop); the mouse-driven yaw of hips / torso / head stays.
    const float abK = 1.0f - ClampF(g_ab.weight, 0.0f, 1.0f);
    const float cK = g_carry.LeanFactor();      // v15.3.4 [Carry]: a grabbed ped must stay locked to the animated body: roll / pitch / sprint drop / feet lean / hip + torso + head yaw all fade out
    const float kM = abK * cK, kY = (g_ab.cfg.keepMouseTilt ? 1.0f : abK) * cK;
    const float lRoll = g_leanRollDeg * kM, lPitch = g_leanPitchDeg * kM, lDrop = g_sprintDrop * kM;
    const float lTorso = g_torsoYawDeg * kY, lHead = g_headYawDeg * kY, lHip = g_hipYawDeg * kY;
    if (fabsf(lRoll) < 0.05f && fabsf(lPitch) < 0.05f &&
        fabsf(lTorso) < 0.05f && fabsf(lHead) < 0.05f && fabsf(lHip) < 0.05f && lDrop < 0.002f) return;
    {
        CVector& fw = ped->GetForward();
        float l = sqrtf(fw.x * fw.x + fw.y * fw.y);
        if (l > 1e-4f) { g_leanFwdX = fw.x / l; g_leanFwdY = fw.y / l; }
    }
    float upRoll = lRoll, upPitch = lPitch;
#ifdef MM_PEDMATH
    if (g7.feetLean && g2.footEnabled && !g_fkBroken && !g_postBroken && !MmInVehicle(ped)) {
        // v14: the part of the lean taken by the whole body pivoting on the planted feet scales with how sure the foot controller is
        float mw = ClampF(g_ik.masterW, 0.0f, 1.0f);
        float k = mw * g7.share;
        float fRoll  = ClampF(lRoll  * k, -g7.maxFeetDeg, g7.maxFeetDeg);
        float fPitch = ClampF(lPitch * k, -g7.maxFeetDeg, g7.maxFeetDeg);
        int prc = PostureApply(ped, clump, fRoll, fPitch, lHip * mw, lDrop * mw);
        if (prc == 0) { upRoll -= fRoll; upPitch -= fPitch; g_postFails = 0; }
        else {
            Log("posture: FAIL code=%d (1 no hierarchy, 2 counts, 3 tree, 4 leg bones, 5 bad values, 6 memory fault)", prc);
            if (++g_postFails >= 3) { g_postBroken = true; Log("posture: DISABLED after 3 failures; the old upper-body lean continues."); }
        }
    }
#endif
    float headPitch = ClampF(lPitch * g7.headUp, -g7.maxHeadPitch, g7.maxHeadPitch);
    int rc = LeanApply(clump, upRoll, upPitch, lTorso, lHead, headPitch);
    if (rc != 0) {
        Log("lean: FAIL code=%d (1=no hierarchy 2=bad node count/pointers 3=node flag stack 4=pivot id %d not found "
            "5=parent order 6=memory fault) hier=%p num=%d matrices=%p nodeInfo=%p pivot=%d method=%s",
            rc, LEAN_PIVOT_NODE_ID, (void*)g_dbgHier, g_dbgNum, (void*)g_dbgMats, (void*)g_dbgInfo, g_dbgPivot,
#ifdef MM_SDK_HIER
            "SDK GetAnimHierarchyFromSkinClump"
#else
            "raw address 0x734A40"
#endif
        );
        if (++g_leanFails >= 3) {
            g_leanBroken = true;
            Log("lean: DISABLED after 3 failures (skeleton structure or call not as expected). "
                "Send the 'lean:' lines of this log to the developer.");
        }
    }
}

static void OnPedRenderInner(CPed* ped) {
    if (!ped) return;
    if (ped != (CPed*)FindPlayerPed()) return;
    void* clump = (void*)ped->m_pRwObject;
    if (!clump) return;
#ifdef MM_PEDMATH
    if (PoseIsOurOutput(clump)) return;   // v15.3: already processed (same pose drawn again)
    // leg IK first (it moves the whole skeleton); lean then rotates the upper body about the moved spine
    FootIkRender(ped, clump);
#endif
    OnPedRenderLeanPart(ped, clump);
#ifdef MM_PEDMATH
    SwingRestoreApply(clump);          // v14.2: last step, the swinging legs keep their animated shape
    StorePoseSig(clump);
#endif
}

// ----------------------------------------------------------------------------
// CSV capture (F10 toggles). One row per association per sampled frame.
// ----------------------------------------------------------------------------
static void CaptureHeader() {
    FILE* f = fopen(g_capPath, "a");
    if (!f) return;
    fprintf(f, "# new capture session\n");
    fprintf(f, "ms,frame,horizSpeed,vertSpeed,idx,animId,group,groupName,blend,delta,time,speed,looped,partial,movement,freezeTrans,isLoco\n");
    fclose(f);
}

static void CaptureRows(CPlayerPed* ped, CAnimBlendAssociation** list, int n) {
    FILE* f = fopen(g_capPath, "a");
    if (!f) return;
    float hs = sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y);
    unsigned long ms = (unsigned long)GetTickCount();
    for (int i = 0; i < n; ++i) {
        CAnimBlendAssociation* a = list[i];
        fprintf(f, "%lu,%u,%.5f,%.5f,%d,%d,%d,%s,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%d\n",
                ms, g_frame, hs, ped->m_vecMoveSpeed.z, i,
                (int)a->m_nAnimId, (int)a->m_nAnimGroup, SafeGroupName(a->m_nAnimGroup),
                a->m_fBlendAmount, a->m_fBlendDelta, a->m_fCurrentTime, a->m_fSpeed,
                (int)a->m_bLooped, (int)a->m_bPartial, (int)a->m_bEnableMovement, (int)a->m_bFreezeTranslation,
                (int)IsLoco((int)a->m_nAnimGroup, (int)a->m_nAnimId));
    }
    fclose(f);
}

static bool GameWindowFocused() {
    HWND fg = GetForegroundWindow();
    if (!fg) return false;
    DWORD pid = 0;
    GetWindowThreadProcessId(fg, &pid);
    return pid == GetCurrentProcessId();
}

static void TickInner() {
    ++g_frame;

    CPlayerPed* ped = FindPlayerPed();
    if (!ped) return;
    RpClump* clump = (RpClump*)ped->m_pRwObject;
    if (!clump) return;

    LARGE_INTEGER t0, t1;
    QueryPerformanceCounter(&t0);

    CAnimBlendAssociation* list[MAX_ASSOCS];
    Diag d;
    int n = CollectAssocs(clump, list, MAX_ASSOCS, d);

    if (n <= 0) {
        // The player always has at least one association on foot. Repeated
        // failure means the list location assumption is wrong on this build.
        if (++g_noListFrames == 600) {
            Log("DISABLED: could not locate a valid animation association list for 600 frames. "
                "clumpOffset=0x%X animData=0x%X headWord=%d words=[%X %X %X %X] faulted=%d. "
                "Send this line to the developer.",
                (unsigned)d.clumpOffset, (unsigned)d.data, d.headWord,
                (unsigned)d.w[0], (unsigned)d.w[1], (unsigned)d.w[2], (unsigned)d.w[3], d.faulted);
            g.enabled = 0;
        }
        return;
    }
    g_noListFrames = 0;
    UpdateVehAnim(list, n);

    bool manualDump = false;
    if (g.dumpKey) {
        static bool prev = false;
        bool down = GameWindowFocused() && (GetAsyncKeyState(g.dumpKey) & 0x8000) != 0;
        manualDump = down && !prev;
        prev = down;
    }

    // Skip the limiter during jumps / falls / climbs (large vertical speed).
    // v15.3: the old test (|vz| > 0.04 on this frame) called a slow fall, the apex of a jump and hovering (superman mod) "ground", so the
    // movement lean and A / D steering stayed on. Now: vertical speed OR "feet not on the ground" flag, held for 0.2 s so it cannot flicker.
    g_frameDt = FrameDt();
    bool airborne = fabsf(ped->m_vecMoveSpeed.z) > g.maxVerticalSpeed;
    {
        bool rawAir = airborne;
        if (!rawAir && !MmInVehicle(ped) && MmStandingFlag(ped) == 0) rawAir = true;
        if (rawAir) g_airHold = 0.2f; else if (g_airHold > 0.0f) g_airHold -= g_frameDt;
        airborne = rawAir || g_airHold > 0.0f;
    }
    g_airReal = airborne;
    // v15.2 [Airborne] Enabled=1: motion matching keeps running in the air. 'mmBlocked' is what v15 called 'airborne' for these stages.
    const bool mmBlocked = airborne && !g9.airMM;

    if (!mmBlocked) {
        for (int i = 0; i < n; ++i) {
            CAnimBlendAssociation* a = list[i];
            // Only touch looping, full-body, destructible animations that carry movement (walk/run/sprint).
            if (!a->m_bLooped || a->m_bPartial || a->m_bIndestructible || !a->m_bEnableMovement) continue;
            float delta = a->m_fBlendDelta;
            float ad = fabsf(delta);
            if (ad > g.maxBlendRate && ad < g.instantThreshold) {
                a->m_fBlendDelta = (delta < 0.0f) ? -g.maxBlendRate : g.maxBlendRate;
                ++g_clampedTotal;
            }
        }
    }

    if (!mmBlocked && g.momentumEnabled) {
        float hs = sqrtf(ped->m_vecMoveSpeed.x * ped->m_vecMoveSpeed.x + ped->m_vecMoveSpeed.y * ped->m_vecMoveSpeed.y);
        ApplyMomentum(list, n, hs);
    }

    AnimDisableUpdate(list, n);          // v15.3: [AnimDisable] decides whether BodyLean + WASD movement may act this tick
    CarryUpdate(ped);                    // v15.3.4: [Carry] a grabbed / carried ped or vehicle fades BodyLean + the turn lag out
    UpdateLean(ped, mmBlocked);
#ifdef MM_PEDMATH
    {   // v12: the old gate (|vz| > 0.04) also switched IK off on stairs / slopes. The capture CSV shows almost every such frame is the
        // jetpack (group 70). The controller itself fades out when both feet are far from the ground, so only block jetpack + real falls.
        bool jet = false, action = false;
        for (int i = 0; i < n; ++i) {
            CAnimBlendAssociation* a = list[i];
            if ((int)a->m_nAnimGroup == 70 && a->m_fBlendAmount > 0.3f) jet = true;
            // v13: a strong, full-body, NON-looping clip of the default ped block is a jump / climb / fall / land / get-up. The legs then
            // follow that clip, not the ground (screenshots bug 4-6: twisted legs after a climb). Locomotion groups (muscular...), idles
            // (playidles, partial) and held crouch are not affected.
            if (a->m_fBlendAmount > 0.35f && !a->m_bLooped && !a->m_bPartial && (int)a->m_nAnimGroup == 0) action = true;
        }
        if (!g_actionGate || !MmDuckKnown(ped) || MmDucking(ped)) action = false;
        static float s_actionHold = 0.0f;
        if (action) s_actionHold = g_actionHold; else if (s_actionHold > 0.0f) s_actionHold -= g_frameDt;
        g_fkAllowed = (fabsf(ped->m_vecMoveSpeed.z) < 0.15f) && !jet && s_actionHold <= 0.0f && !MmDeadPlayer(ped);
    }
    Stage4Update(ped, mmBlocked);
    UpdateVisYaw(ped, airborne);
#ifdef MM_PLAYBACK
    PlaybackUpdate(ped, list, n, airborne);
    TurnClipUpdate(ped, list, n, airborne);
#endif
#endif
    if (g.captureKey) {
        static bool prevC = false;
        bool downC = GameWindowFocused() && (GetAsyncKeyState(g.captureKey) & 0x8000) != 0;
        if (downC && !prevC) {
            g_capturing = !g_capturing;
            Log("capture %s -> %s", g_capturing ? "STARTED" : "STOPPED", g_capPath);
            if (g_capturing) CaptureHeader();
        }
        prevC = downC;
    }
    if (g_capturing && (g_frame % (unsigned)g.captureInterval) == 0) {
        CaptureRows(ped, list, n);
    }

    QueryPerformanceCounter(&t1);
    double us = (double)(t1.QuadPart - t0.QuadPart) * 1000000.0 / (double)g_qpf.QuadPart;
    g_costAccumUs += us;
    ++g_costSamples;
    if (us > g_costMaxUs) g_costMaxUs = us;

    if (manualDump || (g.debug && (g_frame % (unsigned)g.logIntervalFrames) == 0)) {
        DumpState(ped, clump, list, n, d);
#ifdef MM_PEDMATH
        DumpStage34();
#endif
    }
}

// ---- v15.3.1: pose delta published to other plugins (AttachSync) ---------------------------------------------------------------
// This plugin never writes CPed::m_matrix: foot IK, lean, hip yaw and the turn-in-place yaw all act on the skeleton matrices inside the
// ped-render hook. Whatever follows the player through the entity matrix (grabbed peds / vehicles of the heat-vision mod) therefore cannot
// see them. The skeleton before and after OnPedRender's chain is kept for every node and exported as MM_GetPoseDelta; the caller derives
// the rigid transform of any bone from it. Layout must match AttachSync's copy (version 1).
struct MmPoseDelta { unsigned version, size, serial; int num; int ids[64]; float pre[64 * 16]; float post[64 * 16]; };
static MmPoseDelta g_pd;
static bool g_pdValid = false;
static float g_pdClipYaw = 0.0f, g_pdVisYaw = 0.0f;   // v15.3.3: yaw (deg, CCW +) a playing turn clip puts on the skeleton / the display yaw, of the pose in g_pd
static bool PoseCapture(void* clump, float* dst, int* ids, int* numOut) {
    __try {
        uintptr_t hier = GetHierAddr(clump);
        if (!hier) return false;
        int num = *(volatile int*)(hier + 4);
        float* mats = *(float* volatile*)(hier + 8);
        NodeInfoRaw* info = *(NodeInfoRaw* volatile*)(hier + 16);
        if (num < 8 || num > 64 || !mats || !info) return false;
        memcpy(dst, mats, (size_t)num * 64);
        for (int i = 0; i < num; ++i) ids[i] = info[i].nodeId;
        *numOut = num;
        return true;
    } __except (EXCEPTION_EXECUTE_HANDLER) { return false; }
}

static void OnPedRender(CPed* ped) {
    if (!ped) return;
    if (ped != (CPed*)FindPlayerPed()) return;
    void* clump = (void*)ped->m_pRwObject;
    if (!clump) return;
#ifdef MM_PEDMATH
    // the render hook can fire several times per frame on the same matrices: skip if already fully processed
    float cur[16];
    if (g_masterValid && PelvisCopy(clump, cur) && memcmp(cur, g_masterSig, 64) == 0) return;
#endif
#ifdef MM_PEDMATH
    // v15.3.1: skeleton before our chain. A pose that is already the output of the IK stage keeps the earlier 'pre' (same animated pose).
    if (!(g_pdValid && PoseIsOurOutput(clump))) g_pdValid = PoseCapture(clump, g_pd.pre, g_pd.ids, &g_pd.num);
#endif
#ifdef MM_PEDMATH
    TurnClipMeasure(clump);
    g_pdClipYaw = g_tcActive ? g_tcRot : 0.0f;   // v15.3.3: the clip yaw is INSIDE 'pre' (nothing placed from the entity matrix contains it): exported separately
    g_pdVisYaw = g_visYaw;
#endif
    OnPedRenderInner(ped);
#ifdef MM_PEDMATH
    bool applied = false;
    {
        // v11: display yaw = g_visYaw. A playing clip already contributes g_tcRot, so only the remainder is applied.
        float deg = g_visYaw - (g_tcActive ? g_tcRot : 0.0f);
        if (g5.enabled && fabsf(deg) > 0.3f) {
            // v15.2: aiming standing still (g_visAim -> 1): the upper body takes the whole counter-rotation (lead 1) about the pelvis (pivot 0),
            // so arms / head / weapon stay exactly on the aim and only the legs and hips pivot. The weight is smoothed: no pop when an aim starts / ends.
            float lead  = g_tcActive ? 0.0f : g5.lead + (1.0f - g5.lead) * g_visAim;                       // the clip supplies its own anticipation
            float pivot = g_tcActive ? 0.0f : g6.pivot * (1.0f - g_visAim) * Smooth01(fabsf(deg) / 45.0f);
            applied = VisYawApply(clump, deg, lead, pivot);
        }
    }
    (void)applied;
    // v14: record the FINAL pelvis every frame (IK / posture / yaw all move it), so a second render call of the same frame cannot apply them twice
    g_masterValid = PelvisCopy(clump, g_masterSig);
    if (g_pdValid) {   // v15.3.1: skeleton after the whole chain
        int n2 = 0; int ids2[64];
        if (PoseCapture(clump, g_pd.post, ids2, &n2) && n2 == g_pd.num) { g_pd.version = 1; g_pd.size = sizeof(MmPoseDelta); ++g_pd.serial; }
        else g_pdValid = false;
    }
#endif
}

// v15.3.1: exported for AttachSync. Processes the player's pose now if it has not been processed yet (OnPedRender recognises a pose it
// already handled and skips it, so the real render hook later does no second pass), then returns pre / post of every node.
extern "C" __declspec(dllexport) int __cdecl MM_GetPoseDelta(void* ped, MmPoseDelta* out) {
#ifdef MM_PEDMATH
    if (!out || !ped || !g.enabled) return 0;
    if (ped != (void*)FindPlayerPed()) return 0;
    __try { OnPedRender((CPed*)ped); } __except (EXCEPTION_EXECUTE_HANDLER) { return 0; }
    if (!g_pdValid) return 0;
    memcpy(out, &g_pd, sizeof(MmPoseDelta));
    return 1;
#else
    return 0;
#endif
}

// v15.3.3: same as MM_GetPoseDelta, plus the turn-clip yaw. `out` is a MmPoseDelta2; outSize protects against a caller with another layout.
struct MmPoseDelta2 { MmPoseDelta d; unsigned size2; float clipYawDeg; float visYawDeg; float spare; };
extern "C" __declspec(dllexport) int __cdecl MM_GetPoseDelta2(void* ped, void* out, unsigned outSize) {
#ifdef MM_PEDMATH
    if (!out || outSize < sizeof(MmPoseDelta2)) return 0;
    MmPoseDelta2* o = (MmPoseDelta2*)out;
    if (!MM_GetPoseDelta(ped, &o->d)) return 0;
    o->size2 = (unsigned)sizeof(MmPoseDelta2);
    o->clipYawDeg = g_pdClipYaw;
    o->visYawDeg = g_pdVisYaw;
    o->spare = 0.0f;
    return 1;
#else
    return 0;
#endif
}

// v15.3.4: AttachSync (v36.2+) calls this once per frame: state 1 = a grabbed ped / vehicle is on the player (hold task, attached, or hanging on a rig),
// 0 = nothing grabbed. It only sets two variables; the carry mode itself (fade, release delay) runs in CarryUpdate. A request older than ~0.3 s is
// ignored, so nothing stays stuck when the caller goes away.
extern "C" __declspec(dllexport) void __cdecl MM_SetCarry(int state) {
    g_carryExt = state ? 1 : 0;
    g_carryExtStamp = (unsigned)GetTickCount();
}

static void Tick() {
    if (!g.enabled) {
        if (!g_disabledLogged) {
            g_disabledLogged = true;
            Log("plugin inactive (Enabled=0 or self-disabled)");
        }
        return;
    }
    __try {
        TickInner();
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        ++g_faults;
        if (g_faults == 1) Log("fault caught in tick (1/5)");
        if (g_faults >= 5) {
            Log("DISABLED: 5 faults caught in tick");
            g.enabled = 0;
        }
    }
}

// ----------------------------------------------------------------------------
// Plugin entry (static instance, standard Plugin-SDK pattern)
// ----------------------------------------------------------------------------
class MotionMatchingPlugin {
public:
    MotionMatchingPlugin() {
        QueryPerformanceFrequency(&g_qpf);
        ResolvePaths();
        LoadSettings();
        Log("MotionMatching v15.2 (no snap when A/D is held, turn-in-place after vehicles, motion matching in the air, idle aiming, INI-only switches; v15.1: hill/stairs sink fix, FK swing-leg restore, A/D steering, slope lean, vehicle-corpse fix, bend watchdog, SwingLegTilt, swing-leg guard, landing-foot sink fix, swing-leg fixes, corpse robustness, foot-IK gate fixes, feet-driven lean; see ROADMAP) loaded: enabled=%d maxBlendRate=%.2f instantThreshold=%.1f "
            "maxVerticalSpeed=%.3f debug=%d dumpKey=0x%X captureKey=0x%X momentum=%d start=%.2f stop=%.2f blendSmooth=%.2f",
            g.enabled, g.maxBlendRate, g.instantThreshold, g.maxVerticalSpeed, g.debug, g.dumpKey, g.captureKey, g.momentumEnabled, g.startScale, g.stopScale, g.blendSmoothTime);
        Events::gameProcessEvent += []() { Tick(); };
        Log("v15.3.3: MM_GetPoseDelta + MM_GetPoseDelta2 exported (skeleton pre/post and turn-clip yaw for AttachSync: grabbed peds / vehicles / held objects / bone coronas follow the whole-body pose); corpse ground: thickness x%.2f, soft sink %.3f m, attached (carried) peds ignored", g_cc.bodyScale, g_cc.softSink);
        Log("v15.3.4 [Carry]: enabled=%d LeanScale=%.2f KeepTurnLag=%d FadeTime=%.2f ReleaseDelay=%.2f | export MM_SetCarry for AttachSync v36.2+ | while a ped / vehicle is grabbed, BodyLean (speed lean, roll / pitch, sprint drop, feet lean, A / D steering, mouse yaw of hips / torso / head, slope lean) and the display-yaw lag fade out so the grabbed thing cannot drift or swing",
            g_carry.cfg.enabled, g_carry.cfg.leanScale, g_carry.cfg.keepTurnLag, g_carry.cfg.fadeTime, g_carry.cfg.releaseDelay);
#ifdef MM_HAS_PEDRENDER
        Events::pedRenderEvent += [](CPed* ped) { OnPedRender(ped); };
        g_leanHookPresent = true;
#endif
#ifdef MM_PEDMATH
        g_pedMathCompiled = true;
        {
            const char* err = "";
            if (g2.mmEnabled && g_mm.Load(g2.mmPath, &err))
                Log("stage4: database loaded: %u clips, %u frames (%s)", (unsigned)g_mm.clips.size(), g_mm.numFrames, g2.mmPath);
            else if (g2.mmEnabled)
                Log("stage4: no database (%s: %s). Shadow query inactive; see tools/ifp_to_mmdb.py", g2.mmPath, err);
        }
#endif
#ifdef MM_SAFETYHOOK
        Log("FEATURES: SafetyHook + Zydis + Zycore COMPILED IN (BlendAnimation observer hook, installed on first tick)");
#else
        Log("FEATURES: SafetyHook/Zydis NOT compiled in this build (turn clips run without the game-blend observer)");
#endif
        if (g_mm.loaded) Log("turnclip: %u turn-in-place candidate clip(s) in the database", (unsigned)g_mm.turns.size());
#ifdef MM_PEDMATH
        Log("v14: action gate ducking flag %s; corpse sensing %s; feet lean=%d share=%.2f max=%.0f deg pivot=%.2f m; hip lead=%.2f s (max %.0f deg); sprint drop=%.2f m",
            MmDuckKnown((CPed*)nullptr) ? "RESOLVED" : "NOT FOUND in this SDK (gate off, per-foot pose gate protects)",
#ifdef MM_CORPSE
            "COMPILED IN",
#else
            "not compiled in this build",
#endif
            g7.feetLean, g7.share, g7.maxFeetDeg, g7.pivot, g7.hipLead, g7.maxHipDeg, g7.sprintDrop);
        Log("v15: swing-leg restore = FK blend (bone lengths exact); A/D steer=%d (keys 0x%02X/0x%02X, moving-turn lag %.0f deg=%d); slope lean=%d (up %.2f down %.2f side %.2f max %.0f deg); corpses with a vehicle pointer ARE used as ground",
            g8.steer, g8.keyL, g8.keyR, g8.c.movingLagDeg, g8.moving, g8.slope, g8.slopeUp, g8.slopeDown, g8.slopeRoll, g8.slopeMax);
#endif
        Log("v15.2 switches (INI): TurnInPlace GradualTurn=%d VehicleFix=%d (in-vehicle flag %s) | Airborne Enabled=%d | Aiming IdleAim=%d (max lag %.0f deg) | BodyLean=%d FootIK=%d Steer=%d SlopeLean=%d Playback=%d TurnClips=%d | keys: dump 0x%X capture 0x%X only",
            g9.gradualTurn, g9.vehicleFix, MmInVehFlagKnown<CPed>() ? "RESOLVED" : "NOT in this SDK: vehicle animations decide", g9.airMM, g9.aimIdle, g9.aimMaxLag,
            g.leanEnabled, g2.footEnabled, g8.steer, g8.slope, g4.enabled, g6.enabled, g.dumpKey, g.captureKey);
        Log("foot IK v15.3 (ozz-animation foot_ik port): pelvis correction=%d two-bone=%d aim=%d weight=%.2f soften=%.2f foot height %s, ray %.2f m up / %.2f m down, plant clearance %.2f-%.2f m, action gate=%d (hold %.2fs)",
            g_ik.cfg.pelvisCorrection, g_ik.cfg.twoBone, g_ik.cfg.aim, g_ik.cfg.weight, g_ik.cfg.soften, g_ik.cfg.footHeight > 0.0f ? "FIXED from INI" : "auto-measured",
            g_ik.cfg.rayUp, g_ik.cfg.rayDown, g_ik.cfg.plantLo, g_ik.cfg.plantHi, g_actionGate, g_actionHold);
        Log("foot IK v15.3.6: flat ground = hands off: FlatFix=%d (slack %.3f m, flat band %.3f m + %.3f m), foot / toe heights learned only in an upright stance (>= %.2f of the leg); the pull and the hard floor no longer move the feet on flat ground",
            g_ik.cfg.flatFix, g_ik.cfg.flatSlack, g_ik.cfg.flatBand, g_ik.cfg.flatSpan, g_ik.cfg.uprightMin);
        Log("foot IK v15.3.5 [FootIKBig]: enabled=%d - a skeleton whose leg is >= x%.2f of CJ's (%.3f m) gets every foot IK length scaled by its size (max x%.1f, default foot height %.3f m x size); smaller skeletons (CJ, normal peds) are not affected",
            g_ik.cfg.bigEnabled, g_ik.cfg.bigMinScale, g_ik.cfg.bigRefLeg, g_ik.cfg.bigMaxScale, g_ik.cfg.bigFootHeight);
        Log("animdisable v15.3: %u slot(s) from [AnimDisable] (%d token(s) not understood), enabled=%d minBlend=%.2f releaseDelay=%.2fs fadeTime=%.2fs keepMouseTilt=%d: while a listed animation plays, BodyLean + WASD movement are off",
            (unsigned)g_ab.entries.size(), g_abBad, g_ab.cfg.enabled, g_ab.cfg.minBlend, g_ab.cfg.releaseDelay, g_ab.cfg.fadeTime, g_ab.cfg.keepMouseTilt);
        Log("foot IK: %s; starts %s (INI [FootIK] Enabled; no toggle key)", g_pedMathCompiled ? "COMPILED IN" : "not available in this build",
            g2.footEnabled ? "ON" : "OFF");
#if defined(MM_COLL)
        Log("foot IK ground probe: COLLISION casts (map + vehicles + objects + peds)");
#elif defined(MM_COLL_NOPED)
        Log("foot IK ground probe: COLLISION casts (map + vehicles + objects, no peds)");
#else
        Log("foot IK ground probe: MAP ONLY - cars/objects/peds are NOT sensed in this build (see build log)");
#endif
        Log("body lean: ped-render hook %s; lean starts %s (INI [BodyLean] Enabled; no toggle key)",
            g_leanHookPresent ? "COMPILED IN" : "not available in this build",
            g.leanEnabled ? "ON" : "OFF");
    }
} g_motionMatchingPlugin;
