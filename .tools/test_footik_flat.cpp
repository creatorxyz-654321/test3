// tools/test_footik_flat.cpp -- v15.3.6: on FLAT ground the foot IK must leave the animation alone (no shaking, no "invisible object"),
// whatever the animation does (crouch / jump charge, feet pressed into the floor, trembling, hovering) and whatever the calibrated foot height is.
//   g++ -std=c++17 -O1 -I.. test_footik_flat.cpp -o test_footik_flat && ./test_footik_flat        (-I<old dir> to see the failures the fix removes)
#include "mm_footik.h"
#include <stdio.h>
#include <stdlib.h>
using namespace mmik;
static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) ++g_pass; else { ++g_fail; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
static unsigned s_seed = 99u;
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
struct Dim { float S, L1, L2, FH; };
static Dim MakeDim(float S) { Dim d; d.S = S; d.L1 = 0.45f * S; d.L2 = 0.44f * S; d.FH = 0.105f * S; return d; }
static void BuildLeg(const Dim& D, float* mats, const Rig& rig, const Mounts& mt, int f, Vec hip, Vec ankle, float yaw, float toeDrop) {
    Vec fwd = V(-sinf(yaw), cosf(yaw), 0.0f); Vec HA = ankle - hip; float d = Len(HA); Vec dir = HA * (1.0f / d);
    float a = (D.L1 * D.L1 - D.L2 * D.L2 + d * d) / (2.0f * d), h = sqrtf(fmaxf(0.0f, D.L1 * D.L1 - a * a));
    Vec back = fwd - dir * Dot(fwd, dir); back = Norm(back) * -1.0f; Vec knee = hip + dir * a + back * h;
    Vec d1 = Norm(knee - hip), d2 = Norm(ankle - knee); Vec hinge = Norm(Cross(d2, d1)); Vec zth = Cross(hinge, d1), zca = Cross(hinge, d2);
    PutBone(mats, rig.hip[f], M3Mul(Cols(hinge, d1, zth), mt.thigh[f]), hip); PutBone(mats, rig.knee[f], M3Mul(Cols(hinge, d2, zca), mt.calf[f]), knee);
    PutBone(mats, rig.ankle[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle);
    PutBone(mats, rig.toe[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle + fwd * (0.16f * D.S) + V(0, 0, -0.04f * D.S - toeDrop));
}
// pose: pelvis lowered by `drop` (crouch), both ankles `ankleZ` above the ground, toe bones `toeDrop` lower than usual, optional trembling of everything
static void Pose(const Dim& D, float* mats, const Rig& rig, const Mounts& mt, float drop, float ankleZL, float ankleZR, float toeDrop, float yaw = 0.2f) {
    for (int i = 0; i < 160; ++i) mats[i] = 0.0f; M3 I = RotZ(yaw); Vec right = M3Apply(I, V(1, 0, 0)); Vec pel = V(0, 0, 0.88f * D.S - drop);
    PutBone(mats, rig.pelvis, I, pel); PutBone(mats, 9, I, pel + V(0, 0, 0.2f * D.S));
    Vec hipL = pel - right * (0.09f * D.S), hipR = pel + right * (0.09f * D.S);
    BuildLeg(D, mats, rig, mt, 0, hipL, V(hipL.x, hipL.y + 0.05f * D.S, ankleZL), yaw, toeDrop); BuildLeg(D, mats, rig, mt, 1, hipR, V(hipR.x, hipR.y + 0.05f * D.S, ankleZR), yaw, toeDrop);
}
struct Terrain { float z; };   // flat ground at z
static bool Flat(void* ctx, float, float, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) { float gz = ((Terrain*)ctx)->z; *nx = 0; *ny = 0; *nz = 1; if (gz > zTop || gz < zBottom) return false; *z = gz; return true; }
static FrameIn MakeIn(Terrain* t, float speed = 0.0f) { FrameIn in; in.dt = 1.0f / 60.0f; in.rootPos = V(0, 0, t->z + 1.0f); in.rootSpeed = speed; in.allowed = true; in.ground = Flat; in.gctx = t; in.groundRoot = 0; return in; }
static void Run(FootIK& ik, const Rig& rig, const float* anim, float* out, const FrameIn& in) { memcpy(out, anim, 16 * rig.num * sizeof(float)); ik.Update(out, rig, in); ik.Apply(out, rig); }
static void CalibrateStanding(const Dim& D, FootIK& ik, const Rig& rig, const Mounts& mt) {
    Terrain t = { 0 }; float a[160], o[160]; Pose(D, a, rig, mt, 0, D.FH, D.FH, 0); FrameIn in = MakeIn(&t); for (int i = 0; i < 100; ++i) Run(ik, rig, a, o, in);
}
static float MaxDiff(const float* a, const float* b, const Rig& rig) { float m = 0; for (int i = 0; i < rig.num; ++i) for (int k = 12; k < 15; ++k) m = fmaxf(m, fabsf(a[i * 16 + k] - b[i * 16 + k])); return m; }

static void TestFlat(float S) {
    printf("[S=%.2f flat ground: the IK must not touch the animation]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts(); Terrain t = { 0 }; FrameIn in = MakeIn(&t);
    const float tol = 0.0008f * S;
    // A. the calibrated foot height is a little too big / small (it is an average over whatever animation was playing while idle)
    for (int sgn = -1; sgn <= 1; sgn += 2) {
        FootIK ik; CalibrateStanding(D, ik, rig, mt); ik.cal.footHeight += sgn * 0.014f * S; ik.cal.toeHeight += sgn * 0.012f * S;
        float a[160], o[160]; Pose(D, a, rig, mt, 0, D.FH, D.FH, 0);
        float worst = 0; for (int i = 0; i < 90; ++i) { Run(ik, rig, a, o, in); worst = fmaxf(worst, MaxDiff(a, o, rig)); }
        CHECK(worst < tol && fabsf(ik.pelvisZ) < tol, "calibrated foot height off by %+.1f cm: pose changed by %.1f mm, pelvis %.1f mm", sgn * 1.4f * S, worst * 1000, ik.pelvisZ * 1000);
    }
    // B. crouch / jump charge: pelvis 0.3 low, heels pressed 2.5 cm into the floor, toes 2 cm below the calibrated toe height
    {   FootIK ik; CalibrateStanding(D, ik, rig, mt);
        float a[160], o[160]; Pose(D, a, rig, mt, 0.30f * S, D.FH - 0.025f * S, D.FH - 0.025f * S, 0.02f * S);
        float worst = 0; for (int i = 0; i < 120; ++i) { Run(ik, rig, a, o, in); if (i > 30) worst = fmaxf(worst, MaxDiff(a, o, rig)); }
        CHECK(worst < tol, "crouch with the feet pressed 2.5 cm into the floor is lifted by %.1f mm (\"invisible object\")", worst * 1000);
    }
    // C. crouch charge with trembling (13 Hz, +-3 mm body, +-2 mm feet): the IK must add no motion of its own
    {   FootIK ik; CalibrateStanding(D, ik, rig, mt);
        float worstDev = 0, worstStep = 0; Vec prevD[2] = { V(0, 0, 0), V(0, 0, 0) };
        for (int i = 0; i < 240; ++i) {
            float ph = i / 60.0f * 6.2832f * 13.0f;
            float a[160], o[160]; Pose(D, a, rig, mt, 0.28f * S + 0.003f * S * sinf(ph), D.FH - 0.012f * S + 0.002f * S * sinf(ph * 1.3f), D.FH - 0.012f * S + 0.002f * S * sinf(ph * 0.8f + 1.0f), 0.01f * S);
            Run(ik, rig, a, o, in);
            if (i > 40) for (int f = 0; f < 2; ++f) { Vec d = PosOf(o, rig.ankle[f]) - PosOf(a, rig.ankle[f]); worstDev = fmaxf(worstDev, Len(d)); worstStep = fmaxf(worstStep, Len(d - prevD[f])); prevD[f] = d; }
            else for (int f = 0; f < 2; ++f) prevD[f] = PosOf(o, rig.ankle[f]) - PosOf(a, rig.ankle[f]);
        }
        CHECK(worstDev < tol, "trembling crouch: the IK moved an ankle by %.2f mm", worstDev * 1000);
        CHECK(worstStep < 0.5f * tol, "trembling crouch: the IK adds %.2f mm of frame-to-frame motion (shake)", worstStep * 1000);
    }
    // D. feet hovering 6 - 14 cm above the floor (heel lift, kick prep) with a little motion: inside the plant window the old weight amplified it
    {   FootIK ik; CalibrateStanding(D, ik, rig, mt);
        float worst = 0, shake = 0; Vec prev[2] = { V(0, 0, 0), V(0, 0, 0) };
        for (int i = 0; i < 180; ++i) {
            float ph = i / 60.0f * 6.2832f * 2.0f; float h = D.FH + 0.10f * S + 0.04f * S * sinf(ph);
            float a[160], o[160]; Pose(D, a, rig, mt, 0.05f * S, h, h, 0.0f); Run(ik, rig, a, o, in);
            if (i > 30) for (int f = 0; f < 2; ++f) { Vec d = PosOf(o, rig.ankle[f]) - PosOf(a, rig.ankle[f]); worst = fmaxf(worst, Len(d)); shake = fmaxf(shake, Len(d - prev[f])); prev[f] = d; } else for (int f = 0; f < 2; ++f) prev[f] = PosOf(o, rig.ankle[f]) - PosOf(a, rig.ankle[f]);
        }
        CHECK(worst < tol, "hovering feet on flat ground are moved by %.1f mm", worst * 1000);
        (void)shake;
    }
    // E. the calibration must not learn from a crouch: crouch charge first (idle, 3 s), then standing
    {   FootIK ik; float a[160], o[160];
        Pose(D, a, rig, mt, 0.30f * S, D.FH + 0.022f * S, D.FH + 0.022f * S, 0.0f); for (int i = 0; i < 180; ++i) Run(ik, rig, a, o, in);
        Pose(D, a, rig, mt, 0.0f, D.FH, D.FH, 0.0f); for (int i = 0; i < 200; ++i) Run(ik, rig, a, o, in);
        CHECK(ik.cal.heightOk && fabsf(ik.cal.footHeight - D.FH) < 0.004f * S, "foot height learned %.4f (true %.4f, heightOk %d): the crouch charge polluted it", ik.cal.footHeight, D.FH, (int)ik.cal.heightOk);
        CHECK(fabsf(MaxDiff(a, o, rig)) < tol, "standing afterwards: pose changed by %.1f mm", MaxDiff(a, o, rig) * 1000);
    }
    // F. a short odd pose while the ankle frame is being learned must not switch the aim IK off and on again
    {   FootIK ik; float a[160], o[160]; int toggles = 0; bool prev = false;
        for (int i = 0; i < 260; ++i) {
            float tw = (i >= 25 && i < 40) ? 0.55f : 0.0f;                                           // 15 frames with the right foot rolled hard
            Pose(D, a, rig, mt, 0, D.FH, D.FH, 0); if (tw > 0.0f) { Mounts m2 = mt; m2.foot[1] = M3Mul(M3FromQ4(QFromAxisAngle(V(0, 1, 0), tw)), mt.foot[1]); Pose(D, a, rig, m2, 0, D.FH, D.FH, 0); }
            Run(ik, rig, a, o, in);
            if (i > 0 && ik.cal.footOk[1] != prev && prev) ++toggles;
            prev = ik.cal.footOk[1];
        }
        CHECK(toggles == 0, "right ankle frame calibration switched off %d time(s) after it was learned", toggles);
        CHECK(ik.TakeFloorLog() == 0, "no 'held up by a surface' diagnostic on flat ground");
    }
    // G. deep crouch + pressed feet, 3 s: must not trigger the diagnostic either (it is for real objects only)
    {   FootIK ik; CalibrateStanding(D, ik, rig, mt); float a[160], o[160]; Pose(D, a, rig, mt, 0.30f * S, D.FH - 0.03f * S, D.FH - 0.03f * S, 0.02f * S);
        for (int i = 0; i < 180; ++i) Run(ik, rig, a, o, in);
        CHECK(ik.TakeFloorLog() == 0, "no diagnostic during a crouch on flat ground");
    }
}
// A real object under the feet only (a body / box the root probe does not see) must still hold the feet up
static bool RootFlat(void* ctx, float, float, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) { (void)ctx; *nx = 0; *ny = 0; *nz = 1; if (0 > zTop || 0 < zBottom) return false; *z = 0; return true; }
static bool BoxFeet(void*, float, float, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) { *nx = 0; *ny = 0; *nz = 1; float gz = 0.10f; if (gz > zTop || gz < zBottom) return false; *z = gz; return true; }
static void TestRealObjects(float S) {
    printf("[S=%.2f a real surface under the feet (box 10 cm x S / 3 cm) still holds them up]\n", S);
    Dim D = MakeDim(S); Rig rig = MakeRig(); Mounts mt = MakeMounts();
    for (int k = 0; k < 2; ++k) {
        float h = (k == 0 ? 0.10f : 0.03f) * S;
        FootIK ik; CalibrateStanding(D, ik, rig, mt);
        Terrain t = { 0 }; FrameIn in = MakeIn(&t); in.ground = [](void* c, float x, float y, float zt, float zb, float* z, float* nx, float* ny, float* nz) { return (((Terrain*)c)->z > 0.0f) ? BoxFeet(c, x, y, zt, zb, z, nx, ny, nz) : false; };
        // the lambda above cannot capture the height, so use two terrains: feet see a box of height h, the root sees the flat ground
        struct Ctx { float h; }; static Ctx cx; cx.h = h;
        in.ground = [](void* c, float, float, float zt, float zb, float* z, float* nx, float* ny, float* nz) { float gz = ((Ctx*)c)->h; *nx = 0; *ny = 0; *nz = 1; if (gz > zt || gz < zb) return false; *z = gz; return true; };
        in.gctx = &cx; in.groundRoot = RootFlat;
        float a[160], o[160]; Pose(D, a, rig, mt, 0, D.FH, D.FH, 0);
        for (int i = 0; i < 150; ++i) Run(ik, rig, a, o, in);
        if (k == 0) { const char* lg = ik.TakeFloorLog(); CHECK(lg && strstr(lg, "held up"), "a real 10 cm object under both feet is reported: %s", lg ? lg : "(no log)"); }
        for (int f = 0; f < 2; ++f) { float z = PosOf(o, rig.ankle[f]).z; CHECK(z > h + D.FH - 0.012f * S, "foot %d on a %.0f cm surface: ankle %.3f (want >= %.3f)", f, h * 100, z, h + D.FH - 0.012f * S); }
    }
}
int main(int argc, char** argv) {
    float sc[] = { 1.0f, 0.9f, 1.6f, 2.5f }; int n = 4;
    if (argc > 1) { n = argc - 1; for (int i = 0; i < n; ++i) sc[i] = (float)atof(argv[i + 1]); }
    for (int i = 0; i < n; ++i) { s_seed = 99u; TestFlat(sc[i]); TestRealObjects(sc[i]); }
    printf("\n%d checks passed, %d failed\n", g_pass, g_fail); return g_fail ? 1 : 0;
}
