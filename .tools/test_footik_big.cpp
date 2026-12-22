// tools/test_footik_big.cpp -- oversized characters (Hulk skins) vs. the foot IK in mm_footik.h
//   g++ -std=c++17 -O1 -I.. tools/test_footik_big.cpp -o test_footik_big && ./test_footik_big
//
// The SAME synthetic leg rig as test_footik.cpp, uniformly scaled by S (leg length, foot height, hip width, toe length, pelvis height).
// The physics root of a ped is NOT scaled by a skin (the capsule stays 1.0 m above the ground), so rootPos stays at z = 1.0 and the
// scaled skin is fitted so that its soles stand on the ground in the idle pose (what a working Hulk skin does).
// Terrain features are scaled with S too (a Hulk steps over a bigger kerb): the foot IK must behave the same way relative to the leg.
//
// Run against the ORIGINAL header to see how the old code fails:  g++ ... -I../../orig ...   (prints the FAIL lines)
#include "mm_footik.h"
#include <stdio.h>
#include <stdlib.h>

using namespace mmik;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) ++g_pass; else { ++g_fail; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static unsigned s_seed = 777u;
static float Rnd() { s_seed = s_seed * 1664525u + 1013904223u; return (float)((s_seed >> 8) & 0xFFFF) / 65535.0f; }
static float Rnd(float a, float b) { return a + (b - a) * Rnd(); }
static M3 RandRot() { Vec ax = Norm(V(Rnd(-1, 1), Rnd(-1, 1), Rnd(-1, 1))); return M3FromQ4(QFromAxisAngle(ax, Rnd(0, 6.28f))); }
static M3 RotZ(float a) { return M3FromQ4(QFromAxisAngle(V(0, 0, 1), a)); }
static M3 Cols(Vec x, Vec y, Vec z) { M3 R; R.r[0][0] = x.x; R.r[1][0] = x.y; R.r[2][0] = x.z; R.r[0][1] = y.x; R.r[1][1] = y.y; R.r[2][1] = y.z; R.r[0][2] = z.x; R.r[1][2] = z.y; R.r[2][2] = z.z; return R; }
static void PutBone(float* mats, int i, const M3& R, Vec p) { float* m = mats + i * 16; M3ToBone(m, R); m[3] = m[7] = m[11] = 0.0f; m[12] = p.x; m[13] = p.y; m[14] = p.z; m[15] = 1.0f; }

static const int PARENT[10] = { -1, 0, 1, 2, 3, 0, 5, 6, 7, 0 };
struct Mounts { M3 thigh[2], calf[2], foot[2]; };
static Mounts MakeMounts() { Mounts m; for (int f = 0; f < 2; ++f) { m.thigh[f] = RandRot(); m.calf[f] = RandRot(); m.foot[f] = RandRot(); } return m; }
static Rig MakeRig() { Rig r; r.num = 10; r.parent = PARENT; r.pelvis = 0; r.hip[0] = 1; r.knee[0] = 2; r.ankle[0] = 3; r.toe[0] = 4; r.hip[1] = 5; r.knee[1] = 6; r.ankle[1] = 7; r.toe[1] = 8; return r; }

// the rig under test
struct Dim { float S, L1, L2, FH; };
static Dim MakeDim(float S) { Dim d; d.S = S; d.L1 = 0.45f * S; d.L2 = 0.44f * S; d.FH = 0.085f * S; return d; }

static void BuildLeg(const Dim& D, float* mats, const Rig& rig, const Mounts& mt, int f, Vec hip, Vec ankle, float yaw) {
    Vec fwd = V(-sinf(yaw), cosf(yaw), 0.0f);
    Vec HA = ankle - hip; float d = Len(HA);
    Vec dir = HA * (1.0f / d);
    float a = (D.L1 * D.L1 - D.L2 * D.L2 + d * d) / (2.0f * d), h = sqrtf(fmaxf(0.0f, D.L1 * D.L1 - a * a));
    Vec back = fwd - dir * Dot(fwd, dir); back = Norm(back) * -1.0f;
    Vec knee = hip + dir * a + back * h;
    Vec d1 = Norm(knee - hip), d2 = Norm(ankle - knee);
    Vec hinge = Norm(Cross(d2, d1));
    Vec zth = Cross(hinge, d1), zca = Cross(hinge, d2);
    PutBone(mats, rig.hip[f], M3Mul(Cols(hinge, d1, zth), mt.thigh[f]), hip);
    PutBone(mats, rig.knee[f], M3Mul(Cols(hinge, d2, zca), mt.calf[f]), knee);
    PutBone(mats, rig.ankle[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle);
    PutBone(mats, rig.toe[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle + fwd * (0.16f * D.S) + V(0, 0, -0.04f * D.S));
}
// idle pose on flat ground z = g (the ground the root stands on), pelvis above; feet at +-0.09 S
static void IdlePose(const Dim& D, float* mats, const Rig& rig, const Mounts& mt, float yaw = 0.0f, float g = 0.0f, float footExtra = 0.0f, float rootY = 0.0f) {
    for (int i = 0; i < 16 * rig.num; ++i) mats[i] = 0.0f;
    M3 I = RotZ(yaw);
    Vec right = M3Apply(I, V(1, 0, 0));
    Vec pel = V(0, rootY, g + 0.88f * D.S);
    PutBone(mats, rig.pelvis, I, pel);
    PutBone(mats, 9, I, pel + V(0, 0, 0.2f * D.S));
    Vec hipL = pel - right * (0.09f * D.S), hipR = pel + right * (0.09f * D.S);
    BuildLeg(D, mats, rig, mt, 0, hipL, V(hipL.x, hipL.y, g + D.FH + footExtra), yaw);
    BuildLeg(D, mats, rig, mt, 1, hipR, V(hipR.x, hipR.y, g + D.FH + footExtra), yaw);
}

// ground ---------------------------------------------------------------------------------------------------------------------------------
struct Terrain { int kind; float stepY, stepH, slope; float bumpAmp, bumpLen; };   // 0 flat, 1 step for y > stepY, 2 plane z = slope * x, 4 rolling bumps z = amp * sin(x / len) * sin(y / len)
static bool GroundImpl(void* ctx, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) {
    const Terrain* t = (const Terrain*)ctx;
    float gz = 0.0f; *nx = 0; *ny = 0; *nz = 1.0f;
    if (t->kind == 1) { if (y > t->stepY) gz = t->stepH; }
    else if (t->kind == 2) { gz = t->slope * x; Vec n = Norm(V(-t->slope, 0.0f, 1.0f)); *nx = n.x; *ny = n.y; *nz = n.z; }
    else if (t->kind == 4) {
        const float A = t->bumpAmp, Lb = t->bumpLen;
        gz = A * sinf(x / Lb) * sinf(y / Lb);
        float gx = A / Lb * cosf(x / Lb) * sinf(y / Lb), gy = A / Lb * sinf(x / Lb) * cosf(y / Lb);
        Vec n = Norm(V(-gx, -gy, 1.0f)); *nx = n.x; *ny = n.y; *nz = n.z;
    }
    if (gz > zTop || gz < zBottom) return false;
    *z = gz; return true;
}
static Vec AnklePos(const float* m, const Rig& r, int f) { return PosOf(m, r.ankle[f]); }

static FrameIn MakeIn(Terrain* t, Vec root, float speed = 0.0f) { FrameIn in; in.dt = 1.0f / 60.0f; in.rootPos = root; in.rootSpeed = speed; in.allowed = true; in.ground = GroundImpl; in.gctx = t; in.groundRoot = 0; return in; }
static void StepFrames(FootIK& ik, const Rig& rig, const float* anim, float* out, const FrameIn& in, int n) {
    for (int i = 0; i < n; ++i) { memcpy(out, anim, 16 * rig.num * sizeof(float)); ik.Update(out, rig, in); ik.Apply(out, rig); }
}
static void CalibrateFlat(const Dim& D, FootIK& ik, const Rig& rig, const Mounts& mt) {
    Terrain flat = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(D, idle, rig, mt);
    FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 90);
}

// =========================================================================================================================================
static void TestCalibration(float S) {
    printf("[S=%.2f calibration on flat ground]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts();
    float anim[160], out[160]; IdlePose(D, anim, rig, mt, 0.7f);
    Terrain flat = { 0, 0, 0, 0, 0, 0 };
    FootIK ik; FrameIn in = MakeIn(&flat, V(0, 0, 1.0f));
    StepFrames(ik, rig, anim, out, in, 120);
    CHECK(ik.cal.kneeOk[0] && ik.cal.kneeOk[1], "knee hinge learned");
    CHECK(ik.cal.footOk[0] && ik.cal.footOk[1], "ankle frame learned (footOk %d/%d, rejPose %d/%d)", (int)ik.cal.footOk[0], (int)ik.cal.footOk[1], ik.cal.rejPose[0], ik.cal.rejPose[1]);
    CHECK(ik.cal.heightOk && fabsf(ik.cal.footHeight - D.FH) < 0.02f * S, "foot height measured %f (true %f, heightOk %d)", ik.cal.footHeight, D.FH, (int)ik.cal.heightOk);
    float diff = 0; for (int i = 0; i < 160; ++i) diff = fmaxf(diff, fabsf(anim[i] - out[i]));
    CHECK(diff < 2e-3f * S, "flat ground leaves the animated pose alone (max diff %f)", diff);
}

static void TestStairsAndHills(float S) {
    printf("[S=%.2f stairs / downhill / slope]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts();
    const float tol = 0.008f * S;
    // stairs: left foot on a step 0.15 S high
    {   Terrain t = { 1, 0.35f * S, 0.15f * S, 0, 0, 0 };
        float anim[160], out[160]; IdlePose(D, anim, rig, mt, 0.0f, 0.0f, 0.0f, 0.3f * S);
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(D, anim, rig, mt, 0, hl, V(hl.x, 0.50f * S, D.FH), 0.0f);
        Vec hr = PosOf(anim, rig.hip[1]); BuildLeg(D, anim, rig, mt, 1, hr, V(hr.x, 0.15f * S, D.FH), 0.0f);
        FootIK ik; CalibrateFlat(D, ik, rig, mt);
        FrameIn in = MakeIn(&t, V(0, 0.3f * S, 1.0f));
        StepFrames(ik, rig, anim, out, in, 120);
        float zl = AnklePos(out, rig, 0).z, zr = AnklePos(out, rig, 1).z;
        CHECK(fabsf(zl - (0.15f * S + D.FH)) < tol, "left ankle on the step: %f (want %f)", zl, 0.15f * S + D.FH);
        CHECK(fabsf(zr - D.FH) < tol, "right ankle on the floor: %f (want %f)", zr, D.FH);
        CHECK(fabsf(ik.pelvisZ) < 0.015f * S, "no pelvis drop (%f)", ik.pelvisZ);
        float l1 = Len(PosOf(out, rig.knee[0]) - PosOf(out, rig.hip[0])), l2 = Len(PosOf(out, rig.ankle[0]) - PosOf(out, rig.knee[0]));
        CHECK(fabsf(l1 - D.L1) < 2e-3f * S && fabsf(l2 - D.L2) < 2e-3f * S, "bones keep their length %f %f", l1, l2);
    }
    // downhill: right foot + root on a plateau 0.2 S high, left foot over the low floor
    {   Terrain t = { 1, 0.0f, 0.2f * S, 0, 0, 0 };
        float anim[160], out[160]; IdlePose(D, anim, rig, mt, 0.0f, 0.2f * S, 0.0f, 0.08f * S);
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(D, anim, rig, mt, 0, hl, V(hl.x, -0.20f * S, 0.2f * S + D.FH), 0.0f);   // reachable pose, toe still over the low floor (the leg must keep its length)
        FootIK ik; CalibrateFlat(D, ik, rig, mt);
        FrameIn in = MakeIn(&t, V(0, 0.08f * S, 1.2f));
        StepFrames(ik, rig, anim, out, in, 150);
        float zl = AnklePos(out, rig, 0).z, zr = AnklePos(out, rig, 1).z;
        CHECK(fabsf(zl - D.FH) < 1.2f * tol, "left ankle on the low floor: %f (want %f)", zl, D.FH);
        CHECK(fabsf(zr - (0.2f * S + D.FH)) < 1.2f * tol, "right ankle stays on the high floor: %f (want %f)", zr, 0.2f * S + D.FH);
        CHECK(ik.pelvisZ < -0.15f * S && ik.pelvisZ > -0.25f * S, "the body sinks so the low foot reaches: %f (expect %f..%f)", ik.pelvisZ, -0.25f * S, -0.15f * S);
    }
    // slope z = 0.5 x
    {   Terrain t = { 2, 0, 0, 0.5f, 0, 0 };
        float anim[160], out[160]; IdlePose(D, anim, rig, mt);
        FootIK ik; CalibrateFlat(D, ik, rig, mt);
        FrameIn in = MakeIn(&t, V(0, 0, 1.0f));
        StepFrames(ik, rig, anim, out, in, 150);
        Vec n = Norm(V(-0.5f, 0, 1));
        for (int f = 0; f < 2; ++f) {
            Joint aj = JointFromBone(out + rig.ankle[f] * 16);
            float al = Dot(ToWorldVec(aj, ik.cal.soleUp[f]), n);
            Vec A = AnklePos(out, rig, f); Vec onPlane = V(A.x, A.y, 0.5f * A.x);
            float h = Dot(A - onPlane, n);
            CHECK(al > 0.9995f, "sole aligned to the slope: %f", al);
            CHECK(fabsf(h - D.FH) < tol, "sole touches the slope: %f (want %f)", h, D.FH);
        }
    }
    // swing foot 0.3 S in the air must stay as animated, pelvis untouched
    {   Terrain t = { 0, 0, 0, 0, 0, 0 };
        float anim[160], out[160]; IdlePose(D, anim, rig, mt);
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(D, anim, rig, mt, 0, hl, V(hl.x + 0.05f * S, 0.2f * S, D.FH + 0.3f * S), 0.0f);
        FootIK ik; CalibrateFlat(D, ik, rig, mt);
        FrameIn in = MakeIn(&t, V(0, 0, 1.0f));
        StepFrames(ik, rig, anim, out, in, 60);
        CHECK(Len(AnklePos(out, rig, 0) - AnklePos(anim, rig, 0)) < 3e-3f * S, "a swinging foot is not nailed to the ground (%f)", Len(AnklePos(out, rig, 0) - AnklePos(anim, rig, 0)));
        CHECK(fabsf(ik.pelvisZ) < 2e-3f * S, "a swinging foot does not move the pelvis (%f)", ik.pelvisZ);
        CHECK(ik.leg[0].plant < 0.05f, "swing foot weight %f", ik.leg[0].plant);
    }
}

// Spawned / swapped on uneven ground: NO flat idle calibration beforehand (the Hulk skin is put on while standing anywhere)
static void TestColdStart(float S) {
    printf("[S=%.2f cold start on a slope (no flat calibration before)]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts();
    Terrain t = { 2, 0, 0, 0.35f, 0, 0 };
    float anim[160], out[160]; IdlePose(D, anim, rig, mt);
    FootIK ik; FrameIn in = MakeIn(&t, V(0, 0, 1.0f));
    StepFrames(ik, rig, anim, out, in, 240);
    Vec n = Norm(V(-0.35f, 0, 1));
    for (int f = 0; f < 2; ++f) {
        Vec A = AnklePos(out, rig, f); Vec onPlane = V(A.x, A.y, 0.35f * A.x);
        float h = Dot(A - onPlane, n);
        CHECK(fabsf(h - D.FH) < 0.012f * S, "ankle %d at sole height above the slope: %f (want %f; footH used %f)", f, h, D.FH, ik.FootHeight());
        Joint aj = JointFromBone(out + rig.ankle[f] * 16);
        CHECK(ik.cal.footOk[f] && Dot(ToWorldVec(aj, ik.cal.soleUp[f]), n) > 0.998f, "sole aligned (footOk %d)", (int)ik.cal.footOk[f]);
    }
    // CJ-sized skeletons keep the v15.3.4 behaviour on purpose (default 8 cm until measured on flat ground); only oversized ones use the pose-based measurement
    if (S >= 1.3f) CHECK(ik.cal.heightOk && fabsf(ik.cal.footHeight - D.FH) < 0.02f * S, "foot height measured %f (true %f)", ik.cal.footHeight, D.FH);
}

// Standing still on rolling ground: the result must be steady (no flip-flopping corrections frame to frame), feet on the surface, no sinking.
static void TestUnevenStand(float S) {
    printf("[S=%.2f standing on rolling uneven ground]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts();
    Terrain t = { 4, 0, 0, 0, 0.12f * S, 0.55f * S };
    float worstSink = 0, jitter = 0, worstErr = 0; int bad = 0;
    for (int trial = 0; trial < 12; ++trial) {
        float px = Rnd(-3, 3) * S, py = Rnd(-3, 3) * S;
        float g0; { float nx, ny, nz; GroundImpl(&t, px, py, 5, -5, &g0, &nx, &ny, &nz); }
        float anim[160], out[160]; IdlePose(D, anim, rig, mt, Rnd(0, 6.28f), g0);
        for (int i = 0; i < 160; ++i) if ((i & 15) == 12) {}   // (positions below are shifted in x / y by the trial position)
        for (int b = 0; b < 10; ++b) { anim[b * 16 + 12] += px; anim[b * 16 + 13] += py; }
        FootIK ik; FrameIn in = MakeIn(&t, V(px, py, g0 + 1.0f));
        { Terrain flat = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(D, idle, rig, mt); FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 90); }
        StepFrames(ik, rig, anim, out, in, 120);
        Vec prev[2] = { AnklePos(out, rig, 0), AnklePos(out, rig, 1) };
        for (int fr = 0; fr < 60; ++fr) {
            StepFrames(ik, rig, anim, out, in, 1);
            for (int f = 0; f < 2; ++f) {
                Vec A = AnklePos(out, rig, f);
                float gz, nx, ny, nz; GroundImpl(&t, A.x, A.y, 50, -50, &gz, &nx, &ny, &nz);
                float h = A.z - gz;                                        // vertical ankle height above the surface
                worstSink = fminf(worstSink, h - D.FH * 0.9f);
                worstErr = fmaxf(worstErr, fabsf(h - D.FH * 1.0f) / S);
                jitter = fmaxf(jitter, Len(A - prev[f]) / S); prev[f] = A;
            }
        }
        if (worstErr > 0.06f) ++bad;
    }
    CHECK(worstSink > -0.02f * S, "no foot sinks into the ground: worst %f m", worstSink);
    CHECK(jitter < 0.004f, "steady pose, worst frame-to-frame ankle motion %f (x leg scale)", jitter);
    CHECK(worstErr < 0.05f, "soles on the surface: worst ankle-height error %f (x leg scale)", worstErr);
    (void)bad;
}

// Walking over a kerb: the animated foot swings (clearance up to 0.25 S) and lands on a step 0.15 S high. No sinking at any frame.
static void TestWalkOverStep(float S) {
    printf("[S=%.2f walk cycle over a step]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts();
    Terrain t = { 1, 0.1f * S, 0.15f * S, 0, 0, 0 };
    FootIK ik; CalibrateFlat(D, ik, rig, mt);
    float worstSink = 0, worstJump = 0; Vec prev = V(0, 0, 0); bool have = false;
    for (int i = 0; i <= 150; ++i) {
        float ph = (float)i / 150.0f;
        float y = (-0.35f + 0.55f * ph) * S;                          // left foot swings forward and lands on the step
        float up = (ph < 0.8f) ? 0.25f * S * sinf(ph / 0.8f * 3.14159f) : 0.0f;
        float anim[160], out[160]; IdlePose(D, anim, rig, mt);
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(D, anim, rig, mt, 0, hl, V(hl.x, y, D.FH + up), 0.0f);
        FrameIn in = MakeIn(&t, V(0, 0, 1.0f), 1.5f);
        memcpy(out, anim, sizeof anim); ik.Update(out, rig, in); ik.Apply(out, rig);
        Vec A = AnklePos(out, rig, 0);
        float gz = (A.y > 0.1f * S) ? 0.15f * S : 0.0f;
        worstSink = fminf(worstSink, A.z - (gz + D.FH));
        if (have) worstJump = fmaxf(worstJump, Len(A - prev) / S);
        prev = A; have = true;
    }
    CHECK(worstSink > -0.02f * S, "no sinking while landing on the step: worst %f m (x leg scale %f)", worstSink, worstSink / S);
    CHECK(worstJump < 0.045f, "no pops: worst frame-to-frame ankle move %f (x leg scale)", worstJump);
}

int main(int argc, char** argv) {
    float scales[] = { 1.0f, 1.6f, 2.0f, 2.6f, 3.2f };
    int n = 5;
    if (argc > 1) { n = argc - 1; for (int i = 0; i < n; ++i) scales[i] = (float)atof(argv[i + 1]); }
    for (int i = 0; i < n; ++i) {
        s_seed = 777u;
        TestCalibration(scales[i]); TestStairsAndHills(scales[i]); TestColdStart(scales[i]); TestUnevenStand(scales[i]); TestWalkOverStep(scales[i]);
    }
    printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
