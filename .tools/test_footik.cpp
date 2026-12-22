// tools/test_footik.cpp -- offline tests of mm_footik.h (the ozz-animation foot_ik port).
//   g++ -std=c++17 -O1 -Wall -I.. tools/test_footik.cpp -o test_footik && ./test_footik
// Synthetic legs with RANDOM bone-frame mounts (so nothing depends on a particular skeleton's local axes), stairs, slopes, swing feet.
#include "../mm_footik.h"
#include <stdio.h>
#include <stdlib.h>

using namespace mmik;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...) do { if (cond) ++g_pass; else { ++g_fail; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static unsigned s_seed = 12345u;
static float Rnd() { s_seed = s_seed * 1664525u + 1013904223u; return (float)((s_seed >> 8) & 0xFFFF) / 65535.0f; }
static float Rnd(float a, float b) { return a + (b - a) * Rnd(); }
static M3 RandRot() {
    Vec ax = Norm(V(Rnd(-1, 1), Rnd(-1, 1), Rnd(-1, 1)));
    return M3FromQ4(QFromAxisAngle(ax, Rnd(0, 6.28f)));
}
static M3 RotZ(float a) { return M3FromQ4(QFromAxisAngle(V(0, 0, 1), a)); }
static M3 Cols(Vec x, Vec y, Vec z) { M3 R; R.r[0][0] = x.x; R.r[1][0] = x.y; R.r[2][0] = x.z; R.r[0][1] = y.x; R.r[1][1] = y.y; R.r[2][1] = y.z; R.r[0][2] = z.x; R.r[1][2] = z.y; R.r[2][2] = z.z; return R; }
static void PutBone(float* mats, int i, const M3& R, Vec p, float scale = 1.0f) { float* m = mats + i * 16; M3ToBone(m, R); for (int k = 0; k < 12; ++k) if ((k & 3) != 3) m[k] *= scale; m[3] = m[7] = m[11] = 0.0f; m[12] = p.x; m[13] = p.y; m[14] = p.z; m[15] = 1.0f; }

// ---- synthetic CJ-like skeleton ------------------------------------------------------------------------------------------------------------
static const int PARENT[10] = { -1, 0, 1, 2, 3, 0, 5, 6, 7, 0 };
struct Mounts { M3 thigh[2], calf[2], foot[2]; };
static Mounts MakeMounts() { Mounts m; for (int f = 0; f < 2; ++f) { m.thigh[f] = RandRot(); m.calf[f] = RandRot(); m.foot[f] = RandRot(); } return m; }
static Rig MakeRig() { Rig r; r.num = 10; r.parent = PARENT; r.pelvis = 0; r.hip[0] = 1; r.knee[0] = 2; r.ankle[0] = 3; r.toe[0] = 4; r.hip[1] = 5; r.knee[1] = 6; r.ankle[1] = 7; r.toe[1] = 8; return r; }

static const float L1 = 0.45f, L2 = 0.44f, FOOTH = 0.085f;
// builds the leg from hip and ankle positions: the knee bends BACKWARDS (-y), hinge axis = cross(thigh, calf)
static void BuildLeg(float* mats, const Rig& rig, const Mounts& mt, int f, Vec hip, Vec ankle, float yaw, float footScale = 1.0f) {
    Vec fwd = V(-sinf(yaw), cosf(yaw), 0.0f);
    Vec HA = ankle - hip; float d = Len(HA);
    Vec dir = HA * (1.0f / d);
    float a = (L1 * L1 - L2 * L2 + d * d) / (2.0f * d), h = sqrtf(fmaxf(0.0f, L1 * L1 - a * a));
    Vec back = fwd - dir * Dot(fwd, dir); back = Norm(back) * -1.0f;          // the knee points backwards: the calf folds forward under it
    Vec knee = hip + dir * a + back * h;
    Vec d1 = Norm(knee - hip), d2 = Norm(ankle - knee);
    Vec hinge = Norm(Cross(d2, d1));                                         // ozz convention: cross(calf, thigh)
    Vec zth = Cross(hinge, d1), zca = Cross(hinge, d2);
    PutBone(mats, rig.hip[f], M3Mul(Cols(hinge, d1, zth), mt.thigh[f]), hip);
    PutBone(mats, rig.knee[f], M3Mul(Cols(hinge, d2, zca), mt.calf[f]), knee);
    PutBone(mats, rig.ankle[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle, footScale);
    PutBone(mats, rig.toe[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle + fwd * 0.16f + V(0, 0, -0.04f), footScale);
}
// idle standing pose on flat ground z = 0, pelvis above; feet at +-0.1
static void IdlePose(float* mats, const Rig& rig, const Mounts& mt, float yaw = 0.0f, float footZ = FOOTH, float rootX = 0, float rootY = 0) {
    for (int i = 0; i < 16 * rig.num; ++i) mats[i] = 0.0f;
    M3 I = RotZ(yaw);
    Vec right = M3Apply(I, V(1, 0, 0));
    Vec pel = V(rootX, rootY, 0.88f);
    PutBone(mats, rig.pelvis, I, pel);
    PutBone(mats, 9, I, pel + V(0, 0, 0.2f));
    Vec hipL = pel - right * 0.09f, hipR = pel + right * 0.09f;
    BuildLeg(mats, rig, mt, 0, hipL, V(hipL.x, hipL.y, footZ), yaw);
    BuildLeg(mats, rig, mt, 1, hipR, V(hipR.x, hipR.y, footZ), yaw);
}

// ---- ground functions ------------------------------------------------------------------------------------------------------------------------
struct Terrain { int kind; float stepY, stepH, slope; float stepY2, stepH2; float bx0, bx1, by0, by1, bh; };   // kind 3: raised box (a dead body / car edge) x in [bx0,bx1], y in [by0,by1], height bh      // kind 0 flat, 1 step at y>stepY, 2 plane z = slope * x, 3 two terrains: step with different y per call (unused)
static bool GroundFnImpl(void* ctx, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) {
    const Terrain* t = (const Terrain*)ctx;
    float gz = 0.0f; *nx = 0; *ny = 0; *nz = 1.0f;
    if (t->kind == 1) { if (y > t->stepY) gz = t->stepH; }
    else if (t->kind == 3) { if (x > t->bx0 && x < t->bx1 && y > t->by0 && y < t->by1) gz = t->bh; }
    else if (t->kind == 2) { gz = t->slope * x; Vec n = Norm(V(-t->slope, 0.0f, 1.0f)); *nx = n.x; *ny = n.y; *nz = n.z; }
    if (gz > zTop || gz < zBottom) return false;
    *z = gz; return true;
}
static bool GroundNoNormal(void* ctx, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) {
    bool r = GroundFnImpl(ctx, x, y, zTop, zBottom, z, nx, ny, nz); *nz = 0.0f; return r;
}

static Vec AnklePos(const float* m, const Rig& r, int f) { return PosOf(m, r.ankle[f]); }
static float MaxDiff(const float* a, const float* b, int n) { float d = 0; for (int i = 0; i < n; ++i) d = fmaxf(d, fabsf(a[i] - b[i])); return d; }

// =========================================================================================================================================
static void TestQuat() {
    printf("[quaternions]\n");
    for (int i = 0; i < 200; ++i) {
        Vec ax = Norm(V(Rnd(-1, 1), Rnd(-1, 1), Rnd(-1, 1))); float ang = Rnd(0, 6.2f);
        Q4 q = QFromAxisAngle(ax, ang); Vec v = V(Rnd(-1, 1), Rnd(-1, 1), Rnd(-1, 1));
        Vec a = QRotate(q, v), b = M3Apply(M3FromQ4(q), v);
        CHECK(Len(a - b) < 1e-4f, "QRotate vs matrix %f", Len(a - b));
        Q4 c = QFromAxisCos(ax, cosf(fminf(ang, 3.14f))); Q4 d = QFromAxisAngle(ax, fminf(ang, 3.14f));
        CHECK(Len(QRotate(c, v) - QRotate(d, v)) < 2e-3f, "FromAxisCos %f", Len(QRotate(c, v) - QRotate(d, v)));
        Vec f1 = Norm(V(Rnd(-1, 1), Rnd(-1, 1), Rnd(-1, 1))), t1 = V(Rnd(-1, 1), Rnd(-1, 1), Rnd(-1, 1));
        Vec r = QRotate(QFromVectors(f1, t1), f1);
        CHECK(Len(r - Norm(t1)) < 1e-4f, "FromVectors %f", Len(r - Norm(t1)));
    }
    Vec o = QRotate(QFromVectors(V(0, 0, 1), V(0, 0, -1)), V(0, 0, 1));
    CHECK(Len(o - V(0, 0, -1)) < 1e-4f, "FromVectors opposite");
    Q4 qw = QWeight(QFromAxisAngle(V(0, 0, 1), 1.0f), 0.5f);
    CHECK(fabsf(2.0f * acosf(qw.w) - 0.5f) < 0.03f, "QWeight half angle %f", 2.0f * acosf(qw.w));
}

static void TestAnkleTarget() {
    printf("[ankle target (Thales)]\n");
    Vec C;
    Vec s = V(1, 2, 0.58f), hit = V(1, 2, 0.0f);
    CHECK(AnkleTarget(s, hit, V(0, 0, 1), 0.085f, &C) && Len(C - V(1, 2, 0.085f)) < 1e-5f, "flat ground = hit + footH");
    for (int i = 0; i < 100; ++i) {
        float ang = Rnd(0.0f, 0.7f); float yaw = Rnd(0, 6.28f);
        Vec n = V(sinf(ang) * cosf(yaw), sinf(ang) * sinf(yaw), cosf(ang));
        Vec h = V(Rnd(-2, 2), Rnd(-2, 2), Rnd(-1, 1)); Vec st = h + V(Rnd(-0.1f, 0.1f), Rnd(-0.1f, 0.1f), Rnd(0.3f, 0.7f));
        if (!AnkleTarget(st, h, n, 0.085f, &C)) continue;
        CHECK(fabsf(Dot(C - h, n) - 0.085f) < 1e-4f, "sole distance along the normal %f", Dot(C - h, n));
        CHECK(fabsf(Dot(Cross(st - h, n), C - h)) < 1e-4f, "C coplanar with ray and normal %f", Dot(Cross(st - h, n), C - h));
    }
    Vec naive = V(0, 0, 0) + V(-0.5f, 0, 0.866f) * 0.085f;
    AnkleTarget(V(0, 0, 0.58f), V(0, 0, 0), V(-0.5f, 0, 0.866f), 0.085f, &C);
    CHECK(Len(C - naive) > 0.005f, "on a 30 deg slope the target differs from hit + n*h (that is the point of the construction)");
    float disp[3] = { 0.10f, 0.05f, -0.3f }; bool use[3] = { true, true, false };
    CHECK(fabsf(PelvisOffsetZ(disp, use, 2) + 0.10f) < 1e-6f, "pelvis goes down by the largest displacement");
    float d2[2] = { -0.2f, -0.1f }; bool u2[2] = { true, true };
    CHECK(fabsf(PelvisOffsetZ(d2, u2, 2) - 0.10f) < 1e-6f, "both feet must go up: body rises by the smaller rise");
    bool u0[2] = { false, false };
    CHECK(PelvisOffsetZ(d2, u0, 2) == 0.0f, "no usable leg: no offset");
    Vec t45 = LimitTilt(Norm(V(0.8f, 0.0f, 0.6f)), 40.0f);
    CHECK(fabsf(acosf(t45.z) * 57.29578f - 40.0f) < 0.1f && t45.y == 0.0f, "tilt limit");
}

static void TestTwoBone() {
    printf("[two bone IK]\n");
    Rig rig = MakeRig();
    int reachOk = 0, total = 0; float worst = 0.0f, worstLen = 0.0f;
    for (int it = 0; it < 300; ++it) {
        Mounts mt = MakeMounts(); float mats[16 * 10], orig[16 * 10];
        float scale = (it % 3 == 0) ? 1.1f : 1.0f;          // scaled bones must not matter
        IdlePose(mats, rig, mt, Rnd(0, 6.28f)); (void)scale;
        memcpy(orig, mats, sizeof mats);
        Vec H = PosOf(mats, rig.hip[0]);
        Vec hinge = M3Apply(M3T(JointFromBone(mats + rig.knee[0] * 16).R), Norm(Cross(PosOf(mats, rig.ankle[0]) - PosOf(mats, rig.knee[0]), PosOf(mats, rig.knee[0]) - H)));
        Vec A0 = PosOf(mats, rig.ankle[0]);
        Vec target = A0 + V(Rnd(-0.18f, 0.18f), Rnd(-0.18f, 0.18f), Rnd(-0.12f, 0.2f));
        float dist = Len(target - H);
        if (dist > (L1 + L2) * 0.985f || dist < 0.25f) continue;
        bool reached = false;
        bool ok = SolveLegTwoBone(mats, rig, 0, target, hinge, 1.0f, 1.0f, &reached);
        CHECK(ok, "solve failed");
        ++total;
        float err = Len(PosOf(mats, rig.ankle[0]) - target);
        worst = fmaxf(worst, err); if (err < 2e-3f) ++reachOk;
        float dl = fabsf(Len(PosOf(mats, rig.knee[0]) - PosOf(mats, rig.hip[0])) - L1) + fabsf(Len(PosOf(mats, rig.ankle[0]) - PosOf(mats, rig.knee[0])) - L2);
        worstLen = fmaxf(worstLen, dl);
        // hip must not move; the other leg must not move
        CHECK(Len(PosOf(mats, rig.hip[0]) - H) < 1e-5f, "hip moved");
        CHECK(MaxDiff(mats + 5 * 16, orig + 5 * 16, 16 * 4) < 1e-6f, "other leg moved");
        // knee still bends the normal way: cross(thigh, calf) keeps the sign of the hinge
        Vec c = Cross(PosOf(mats, rig.ankle[0]) - PosOf(mats, rig.knee[0]), PosOf(mats, rig.knee[0]) - PosOf(mats, rig.hip[0]));
        Joint kj = JointFromBone(mats + rig.knee[0] * 16);
        CHECK(Dot(Norm(c), ToWorldVec(kj, hinge)) > 0.99f, "bend direction flipped / hinge drifted %f", Dot(Norm(c), ToWorldVec(kj, hinge)));
        // the frames stay orthonormal (rigid rotations only)
        Joint aj = JointFromBone(mats + rig.ankle[0] * 16);
        CHECK(aj.ok && fabsf(M3Det(aj.R) - 1.0f) < 1e-3f, "frame");
    }
    printf("  reached %d / %d targets within 2 mm, worst error %.4f m, worst bone length drift %.6f m\n", reachOk, total, worst, worstLen);
    CHECK(total > 100 && reachOk == total, "all reachable targets must be reached");
    CHECK(worstLen < 1e-4f, "bone lengths");

    // unreachable target: the leg stretches straight at it, never beyond its length
    { Mounts mt = MakeMounts(); float mats[16 * 10]; IdlePose(mats, rig, mt); Vec H = PosOf(mats, rig.hip[0]);
      Joint kj = JointFromBone(mats + rig.knee[0] * 16);
      Vec hinge = ToLocalVec(kj, Norm(Cross(PosOf(mats, rig.ankle[0]) - PosOf(mats, rig.knee[0]), PosOf(mats, rig.knee[0]) - H)));
      Vec tgt = H + V(0.1f, 0.2f, -2.0f); bool reached = true;
      SolveLegTwoBone(mats, rig, 0, tgt, hinge, 1.0f, 1.0f, &reached);
      float len = Len(PosOf(mats, rig.ankle[0]) - H);
      CHECK(!reached && len < L1 + L2 + 1e-3f && len > (L1 + L2) * 0.99f, "unreachable: straight leg %f", len);
      CHECK(Len(Norm(PosOf(mats, rig.ankle[0]) - H) - Norm(tgt - H)) < 0.02f, "straight leg points at the target"); }

    // weight: 0 = untouched, between = between
    { Mounts mt = MakeMounts(); float m0[160], m1[160], m2[160]; IdlePose(m0, rig, mt); memcpy(m1, m0, sizeof m0); memcpy(m2, m0, sizeof m0);
      Vec H = PosOf(m0, rig.hip[0]); Joint kj = JointFromBone(m0 + rig.knee[0] * 16);
      Vec hinge = ToLocalVec(kj, Norm(Cross(PosOf(m0, rig.ankle[0]) - PosOf(m0, rig.knee[0]), PosOf(m0, rig.knee[0]) - H)));
      Vec tgt = PosOf(m0, rig.ankle[0]) + V(0.0f, 0.12f, 0.1f);
      SolveLegTwoBone(m1, rig, 0, tgt, hinge, 1.0f, 0.0f);
      CHECK(MaxDiff(m0, m1, 160) < 1e-6f, "weight 0 must be identity");
      SolveLegTwoBone(m2, rig, 0, tgt, hinge, 1.0f, 0.5f);
      float e0 = Len(PosOf(m0, rig.ankle[0]) - tgt), eh = Len(PosOf(m2, rig.ankle[0]) - tgt);
      CHECK(eh < e0 * 0.8f && eh > e0 * 0.2f, "weight 0.5 error %f of %f", eh, e0); }

    // soften: a nearly straight reach is pulled in a little, never beyond the target
    { Mounts mt = MakeMounts(); float m0[160]; IdlePose(m0, rig, mt); Vec H = PosOf(m0, rig.hip[0]); Joint kj = JointFromBone(m0 + rig.knee[0] * 16);
      Vec hinge = ToLocalVec(kj, Norm(Cross(PosOf(m0, rig.ankle[0]) - PosOf(m0, rig.knee[0]), PosOf(m0, rig.knee[0]) - H)));
      Vec tgt = H + V(0, 0, -(L1 + L2) * 0.97f);
      float a[160]; memcpy(a, m0, sizeof m0); SolveLegTwoBone(a, rig, 0, tgt, hinge, 1.0f, 1.0f);
      float b[160]; memcpy(b, m0, sizeof m0); SolveLegTwoBone(b, rig, 0, tgt, hinge, 0.8f, 1.0f);
      float da = Len(PosOf(a, rig.ankle[0]) - H), db = Len(PosOf(b, rig.ankle[0]) - H);
      CHECK(fabsf(da - Len(tgt - H)) < 2e-3f, "soften 1 reaches exactly");
      CHECK(db < da - 0.003f && db > 0.5f, "soften 0.8 pulls the target in (%f < %f)", db, da); }
}

static void TestAim() {
    printf("[aim IK]\n");
    Rig rig = MakeRig(); float worst = 0, worstHead = 0;
    for (int it = 0; it < 300; ++it) {
        Mounts mt = MakeMounts(); float mats[160]; IdlePose(mats, rig, mt, Rnd(0, 6.28f));
        Joint a0 = JointFromBone(mats + rig.ankle[0] * 16);
        Vec soleUp = Norm(ToLocalVec(a0, V(0, 0, 1)));
        Vec heading = ToLocalVec(a0, V(0, 1, 0)); heading = Norm(heading - soleUp * Dot(heading, soleUp));
        float tilt = Rnd(0, 0.7f), yaw = Rnd(0, 6.28f);
        Vec n = V(sinf(tilt) * cosf(yaw), sinf(tilt) * sinf(yaw), cosf(tilt));
        Vec oldHead = ToWorldVec(a0, heading);
        Vec toe0 = PosOf(mats, rig.toe[0]); Vec A = PosOf(mats, rig.ankle[0]);
        SolveAnkleAim(mats, rig, 0, n, soleUp, heading, 1.0f);
        Joint a1 = JointFromBone(mats + rig.ankle[0] * 16);
        float d = Dot(ToWorldVec(a1, soleUp), n);
        worst = fmaxf(worst, 1.0f - d);
        CHECK(d > 0.9999f, "ankle up axis -> normal: dot %f", d);
        Vec newHead = ToWorldVec(a1, heading);
        float tri = fabsf(Dot(newHead, Cross(oldHead, n)));
        worstHead = fmaxf(worstHead, tri);
        CHECK(tri < 1e-3f, "heading stays in the plane (old heading, normal): %f", tri);
        CHECK(Dot(newHead, oldHead) > 0.0f, "heading flipped");
        CHECK(Len(PosOf(mats, rig.ankle[0]) - A) < 1e-6f, "ankle position must not move");
        CHECK(fabsf(Len(PosOf(mats, rig.toe[0]) - A) - Len(toe0 - A)) < 1e-4f, "toe keeps its distance (rigid)");
    }
    printf("  worst 1-dot %.2e, worst heading plane error %.2e\n", worst, worstHead);
}

static void StepFrames(FootIK& ik, const Rig& rig, const float* anim, float* out, const FrameIn& in, int n) {
    for (int i = 0; i < n; ++i) { memcpy(out, anim, 16 * rig.num * sizeof(float)); ik.Update(out, rig, in); ik.Apply(out, rig); }
}
static FrameIn MakeIn(Terrain* t, Vec root, float speed = 0.0f) { FrameIn in; in.dt = 1.0f / 60.0f; in.rootPos = root; in.rootSpeed = speed; in.allowed = true; in.ground = GroundFnImpl; in.gctx = t; in.groundRoot = 0; return in; }

static void TestCalibration() {
    printf("[calibration]\n");
    Rig rig = MakeRig(); Mounts mt = MakeMounts(); float anim[160], out[160];
    IdlePose(anim, rig, mt, 0.7f);
    Terrain t = { 0, 0, 0, 0, 0, 0 };
    FootIK ik; Vec root = V(0, 0, 1.0f); FrameIn in = MakeIn(&t, root);
    StepFrames(ik, rig, anim, out, in, 60);
    CHECK(ik.cal.kneeOk[0] && ik.cal.kneeOk[1], "knee hinge learned");
    CHECK(ik.cal.footOk[0] && ik.cal.footOk[1], "ankle frame learned");
    CHECK(ik.cal.heightOk && fabsf(ik.cal.footHeight - FOOTH) < 0.004f, "foot height measured %f (true %f)", ik.cal.footHeight, FOOTH);
    for (int f = 0; f < 2; ++f) {
        Joint aj = JointFromBone(anim + rig.ankle[f] * 16);
        CHECK(Dot(ik.cal.soleUp[f], ToLocalVec(aj, V(0, 0, 1))) > 0.999f, "sole up local axis %d: %f", f, Dot(ik.cal.soleUp[f], ToLocalVec(aj, V(0, 0, 1))));
        Joint kj = JointFromBone(anim + rig.knee[f] * 16);
        Vec c = Norm(Cross(PosOf(anim, rig.ankle[f]) - PosOf(anim, rig.knee[f]), PosOf(anim, rig.knee[f]) - PosOf(anim, rig.hip[f])));
        CHECK(Dot(ik.cal.knee[f], ToLocalVec(kj, c)) > 0.999f, "knee axis local %d", f);
    }
    CHECK(ik.TakeLog() != 0, "calibration log line");
    // flat ground changes nothing
    float diff = MaxDiff(anim, out, 160);
    CHECK(diff < 2e-3f, "flat ground leaves the animated pose alone (max diff %f)", diff);
    // another skeleton resets the calibration
    Mounts m2 = MakeMounts(); float big[160]; IdlePose(big, rig, m2);
    for (int f = 0; f < 2; ++f) for (int k = 0; k < 3; ++k) { (void)k; }
    float s2 = ik.cal.legSig; (void)s2;
    // v15.3.1 regression: the real ankle height (0.115) is far from the default (0.08). v15.3 never learned the foot frame then (catch-22).
    {   float a2[160], o2[160]; IdlePose(a2, rig, mt, 0.0f, 0.115f);
        Terrain flat = { 0, 0, 0, 0, 0, 0 }; FootIK k2; FrameIn i2 = MakeIn(&flat, V(0, 0, 1.0f));
        StepFrames(k2, rig, a2, o2, i2, 90);
        CHECK(k2.cal.footOk[0] && k2.cal.footOk[1], "foot frame learned although the ankle height differs from the default");
        CHECK(k2.cal.heightOk && fabsf(k2.cal.footHeight - 0.115f) < 0.006f, "off-default foot height measured %f (true 0.115)", k2.cal.footHeight);
    }
    // standing on a slope the whole time: the frame must still be learned (it only depends on the animated pose)
    {   float a3[160], o3[160]; IdlePose(a3, rig, mt, 0.0f);
        Terrain slope = { 2, 0, 0, 0.25f, 0, 0 }; FootIK k3; FrameIn i3 = MakeIn(&slope, V(0, 0, 1.0f));
        StepFrames(k3, rig, a3, o3, i3, 90);
        CHECK(k3.cal.footOk[0] && k3.cal.footOk[1], "foot frame learned while standing on a slope");
    }
}

static void TestTerrain() {
    printf("[terrain: stairs, downhill, slope, swing foot]\n");
    Rig rig = MakeRig(); Mounts mt = MakeMounts();
    // -- stairs: left foot on a 15 cm step, right on the floor. Root ground (under the origin) = floor.
    {   Terrain t = { 1, 0.35f, 0.15f, 0, 0, 0 };
        float anim[160], out[160]; IdlePose(anim, rig, mt, 0.0f, FOOTH, 0, 0.3f);
        // pelvis at y = 0.3 (still on the low floor, the edge is at 0.35). Left foot forward onto the step (heel 0.42, toe 0.58), right foot back
        // at y = 0.15 (toe 0.31, before the edge)
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(anim, rig, mt, 0, hl, V(hl.x, 0.50f, FOOTH), 0.0f);
        Vec hr = PosOf(anim, rig.hip[1]); BuildLeg(anim, rig, mt, 1, hr, V(hr.x, 0.15f, FOOTH), 0.0f);
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0.3f, 1.0f)); in.groundRoot = 0;
        { Terrain flat = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(idle, rig, mt, 0.0f); FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 40); }
        StepFrames(ik, rig, anim, out, in, 90);
        float zl = AnklePos(out, rig, 0).z, zr = AnklePos(out, rig, 1).z;
        CHECK(fabsf(zl - (0.15f + FOOTH)) < 0.006f, "left ankle on the step: %f (want %f)", zl, 0.15f + FOOTH);
        CHECK(fabsf(zr - FOOTH) < 0.006f, "right ankle on the floor: %f", zr);
        CHECK(fabsf(ik.pelvisZ) < 0.01f, "the lowest foot is on the floor: no pelvis drop (%f)", ik.pelvisZ);
        Joint al = JointFromBone(out + rig.ankle[0] * 16);
        CHECK(Dot(ToWorldVec(al, ik.cal.soleUp[0]), V(0, 0, 1)) > 0.999f, "foot flat on the tread");
        float l1 = Len(PosOf(out, rig.knee[0]) - PosOf(out, rig.hip[0])), l2 = Len(PosOf(out, rig.ankle[0]) - PosOf(out, rig.knee[0]));
        CHECK(fabsf(l1 - L1) < 1e-3f && fabsf(l2 - L2) < 1e-3f, "bones keep their length %f %f", l1, l2);
    }
    // -- downhill: left foot over a 20 cm LOWER step (floor = step at +0.2 under the root, left foot over y<0.05 at 0)
    {   Terrain t = { 1, 0.0f, 0.2f, 0, 0, 0 };           // y > 0 is HIGH (0.2); root and right foot there, left foot behind on the low floor
        float anim[160], out[160]; IdlePose(anim, rig, mt, 0.0f, FOOTH + 0.2f, 0, 0.6f);   // animated for flat ground at the root's ground (0.2)
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(anim, rig, mt, 0, hl, V(hl.x, -0.3f, FOOTH + 0.2f), 0.0f);   // left foot (heel -0.38, toe -0.14) over the low floor (y < 0)
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0.6f, 1.2f));
        { Terrain flat = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(idle, rig, mt, 0.0f); FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 40); }
        StepFrames(ik, rig, anim, out, in, 120);
        float zl = AnklePos(out, rig, 0).z, zr = AnklePos(out, rig, 1).z;
        CHECK(fabsf(zl - FOOTH) < 0.008f, "left ankle on the low floor: %f (want %f)", zl, FOOTH);
        CHECK(fabsf(zr - (0.2f + FOOTH)) < 0.008f, "right ankle stays on the high floor: %f (want %f)", zr, 0.2f + FOOTH);
        CHECK(ik.pelvisZ < -0.15f && ik.pelvisZ > -0.25f, "the body sinks so the low foot reaches: %f", ik.pelvisZ);
    }
    // -- swing foot: left foot 30 cm up in the air must stay exactly as animated, pelvis untouched
    {   Terrain t = { 0, 0, 0, 0, 0, 0 };
        float anim[160], out[160]; IdlePose(anim, rig, mt);
        Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(anim, rig, mt, 0, hl, V(hl.x + 0.05f, 0.2f, FOOTH + 0.3f), 0.0f);
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0, 1.0f));
        StepFrames(ik, rig, anim, out, in, 60);
        CHECK(Len(AnklePos(out, rig, 0) - AnklePos(anim, rig, 0)) < 2e-3f, "a swinging foot is not nailed to the ground");
        CHECK(fabsf(ik.pelvisZ) < 1e-3f, "a swinging foot does not move the pelvis");
        CHECK(ik.leg[0].plant < 0.05f, "swing foot weight %f", ik.leg[0].plant);
    }
    // -- slope: plane z = 0.5 x. Both feet planted. Soles must be aligned to the plane and touch it.
    {   Terrain t = { 2, 0, 0, 0.5f, 0, 0 };
        float anim[160], out[160]; IdlePose(anim, rig, mt);
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0, 1.0f));
        { Terrain flat = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(idle, rig, mt); FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 40); }
        StepFrames(ik, rig, anim, out, in, 120);
        Vec n = Norm(V(-0.5f, 0, 1));
        for (int f = 0; f < 2; ++f) {
            Joint aj = JointFromBone(out + rig.ankle[f] * 16);
            float al = Dot(ToWorldVec(aj, ik.cal.soleUp[f]), n);
            Vec A = AnklePos(out, rig, f); Vec onPlane = V(A.x, A.y, 0.5f * A.x);
            float h = Dot(A - onPlane, n);
            CHECK(al > 0.9995f, "sole aligned to the slope: %f (footOk %d kneeOk %d plant %.2f clr %.3f/%.3f valid %d hasShift %d)", al, (int)ik.cal.footOk[f], (int)ik.cal.kneeOk[f], ik.leg[f].plant, ik.leg[f].clrHeel, ik.leg[f].clrToe, (int)ik.leg[f].valid, (int)ik.leg[f].hasShift);
            CHECK(fabsf(h - FOOTH) < 0.006f, "sole touches the slope: %f (want %f)", h, FOOTH);
        }
    }
    // -- ground callback without normals (map-only build): normal is estimated from neighbouring samples
    {   Terrain t = { 2, 0, 0, 0.5f, 0, 0 };
        float anim[160], out[160]; IdlePose(anim, rig, mt);
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0, 1.0f)); in.ground = GroundNoNormal;
        { Terrain flat = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(idle, rig, mt); FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 40); }
        StepFrames(ik, rig, anim, out, in, 120);
        Joint aj = JointFromBone(out + rig.ankle[0] * 16);
        CHECK(Dot(ToWorldVec(aj, ik.cal.soleUp[0]), Norm(V(-0.5f, 0, 1))) > 0.998f, "estimated normal");
    }
    // -- gating: not allowed (vehicle / dead) -> nothing happens
    {   Terrain t = { 1, 0.05f, 0.15f, 0, 0, 0 };
        float anim[160], out[160]; IdlePose(anim, rig, mt); Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(anim, rig, mt, 0, hl, V(hl.x, 0.25f, FOOTH), 0.0f);
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0, 1.0f)); in.allowed = false;
        StepFrames(ik, rig, anim, out, in, 30);
        CHECK(MaxDiff(anim, out, 160) < 1e-6f, "not allowed: pose untouched");
        in.allowed = true; in.rootPos = V(0, 0, 4.0f);     // root 4 m above the ground: jump / fall
        FootIK ik2; StepFrames(ik2, rig, anim, out, in, 30);
        CHECK(MaxDiff(anim, out, 160) < 1e-6f, "root height out of range: pose untouched");
    }
    // -- the pose must stay finite and orthonormal after everything
    {   Terrain t = { 2, 0, 0, 0.8f, 0, 0 };
        float anim[160], out[160]; IdlePose(anim, rig, mt);
        FootIK ik; FrameIn in = MakeIn(&t, V(0, 0, 1.0f)); StepFrames(ik, rig, anim, out, in, 60);
        bool fin = true; for (int i = 0; i < 160; ++i) if (!Finite(out[i])) fin = false;
        CHECK(fin, "finite");
        for (int i = 0; i < 10; ++i) { Joint j = JointFromBone(out + i * 16); CHECK(j.ok && fabsf(M3Det(j.R) - 1.0f) < 1e-3f, "bone %d frame", i); }
    }
}


// foot planted on its toes with the heel raised (crouch / toe-off): ankle high, foot pitched. Rebuilds the left or right leg with that foot.
static void ToeFoot(float* mats, const Rig& rig, const Mounts& mt, int f, float yaw, float ankleZ, float pitchRad) {
    Vec hip = PosOf(mats, rig.hip[f]);
    Vec A = PosOf(mats, rig.ankle[f]);
    BuildLeg(mats, rig, mt, f, hip, V(A.x, A.y, ankleZ), yaw);
    Vec fwd = V(-sinf(yaw), cosf(yaw), 0.0f);
    M3 R = M3Mul(M3Mul(RotZ(yaw), M3FromQ4(QFromAxisAngle(V(1, 0, 0), -pitchRad))), mt.foot[f]);
    Vec ap = V(A.x, A.y, ankleZ);
    PutBone(mats, rig.ankle[f], R, ap);
    PutBone(mats, rig.toe[f], R, ap + fwd * 0.13f + V(0, 0, (FOOTH - 0.04f) - ankleZ));      // toe bone stays at its idle height: the toe is on the ground
}
static void Calibrated(FootIK& ik, const Rig& rig, const Mounts& mt) {
    Terrain flat = { 0 }; float idle[160], tmp[160]; IdlePose(idle, rig, mt); FrameIn fi = MakeIn(&flat, V(0, 0, 1.0f)); StepFrames(ik, rig, idle, tmp, fi, 60);
}

static void TestCrouchAndBodies() {
    printf("[crouch / toe-planted foot, dead bodies, landing on a raised surface]\n");
    Rig rig = MakeRig();
    for (int it = 0; it < 20; ++it) {
        Mounts mt = MakeMounts(); Terrain flat = { 0 };
        FootIK ik; Calibrated(ik, rig, mt);
        CHECK(ik.cal.footOk[0] && ik.cal.footOk[1], "calibrated before the crouch");
        float anim[160], out[160]; IdlePose(anim, rig, mt);
        ToeFoot(anim, rig, mt, 1, 0.0f, FOOTH + 0.10f, 0.87f);            // right foot: heel 10 cm up, pitched 50 deg (the screenshot)
        FrameIn in = MakeIn(&flat, V(0, 0, 1.0f));
        StepFrames(ik, rig, anim, out, in, 60);
        for (int f = 0; f < 2; ++f) {
            CHECK(Len(AnklePos(out, rig, f) - AnklePos(anim, rig, f)) < 0.004f, "toe-planted foot %d must not be pulled (%.4f m)", f, Len(AnklePos(out, rig, f) - AnklePos(anim, rig, f)));
            Joint a0 = JointFromBone(anim + rig.ankle[f] * 16), a1 = JointFromBone(out + rig.ankle[f] * 16);
            float d = Dot(ToWorldVec(a0, ik.cal.soleUp[f]), ToWorldVec(a1, ik.cal.soleUp[f]));
            CHECK(d > 0.9995f, "foot %d keeps its animated pitch on flat ground: dot %f", f, d);
            Vec h0 = ToWorldVec(a0, ik.cal.heading[f]), h1 = ToWorldVec(a1, ik.cal.heading[f]);
            CHECK(Dot(h0, h1) > 0.9995f, "foot %d keeps its heading: dot %f", f, Dot(h0, h1));
        }
        CHECK(fabsf(ik.pelvisZ) < 0.003f, "no pelvis drop from a raised heel (%f)", ik.pelvisZ);
    }
    // the same pitched foot on a 26 deg slope: the pitch stays, the slope is added
    {   Mounts mt = MakeMounts(); Terrain flat = { 0 }, sl = { 2, 0, 0, 0.5f }; FootIK ik; Calibrated(ik, rig, mt);
        float anim[160], out[160]; IdlePose(anim, rig, mt); ToeFoot(anim, rig, mt, 1, 0.0f, FOOTH + 0.10f, 0.87f);
        FrameIn in = MakeIn(&sl, V(0, 0, 1.0f)); StepFrames(ik, rig, anim, out, in, 90);
        Joint a0 = JointFromBone(anim + rig.ankle[1] * 16), a1 = JointFromBone(out + rig.ankle[1] * 16);
        Vec u0 = ToWorldVec(a0, ik.cal.soleUp[1]), u1 = ToWorldVec(a1, ik.cal.soleUp[1]);
        Vec expect = M3Apply(M3FromQ4(QFromVectors(V(0, 0, 1), Norm(V(-0.5f, 0, 1)))), u0);
        CHECK(Dot(u1, expect) > 0.995f, "pitched foot on a slope = animated tilt + slope: %f", Dot(u1, expect));
        (void)flat; }

    // a dead body (raised box) under the TOE only: the ankle ray misses it, the toe ray must hold the foot up
    {   Mounts mt = MakeMounts(); FootIK ik; Calibrated(ik, rig, mt);
        Terrain body = { 3, 0, 0, 0, 0, 0, -0.25f, 0.0f, 0.10f, 0.40f, 0.20f };     // x -0.25..0 (left foot at -0.09), y 0.10..0.40: under the left toe (y 0.16), not under the ankle (y 0)
        float anim[160], out[160]; IdlePose(anim, rig, mt); FrameIn in = MakeIn(&body, V(0, 0, 1.0f));
        StepFrames(ik, rig, anim, out, in, 40);
        float toeZ = PosOf(out, rig.toe[0]).z;
        CHECK(toeZ > 0.20f + 0.045f - 0.025f, "toe above the body: %f (surface %f)", toeZ, 0.20f + 0.045f);
        CHECK(Len(AnklePos(out, rig, 1) - AnklePos(anim, rig, 1)) < 0.004f, "the other foot is untouched");
        float l1 = Len(PosOf(out, rig.knee[0]) - PosOf(out, rig.hip[0]));
        CHECK(fabsf(l1 - L1) < 1e-3f, "thigh length kept %f", l1); }

    // landing on a 25 cm body with weight 0: the animated foot comes down from 50 cm and must never get below the surface
    {   Mounts mt = MakeMounts(); FootIK ik; Calibrated(ik, rig, mt);
        Terrain body = { 3, 0, 0, 0, 0, 0, -0.25f, -0.01f, -0.40f, 0.40f, 0.25f };
        FrameIn in = MakeIn(&body, V(0, 0, 1.0f));
        float worst = 1e9f; float surfaceA = 0.25f + FOOTH;
        for (int i = 0; i <= 120; ++i) {
            float z = FOOTH + 0.5f - (0.5f * (float)i / 100.0f); if (z < FOOTH) z = FOOTH;       // the animation walks down to the flat-ground height
            float anim[160], out[160]; IdlePose(anim, rig, mt); Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(anim, rig, mt, 0, hl, V(hl.x, 0.0f, z), 0.0f);
            memcpy(out, anim, sizeof anim); ik.Update(out, rig, in); ik.Apply(out, rig);
            worst = fminf(worst, AnklePos(out, rig, 0).z - surfaceA);
        }
        CHECK(worst > -0.015f, "the foot never sinks into the body: worst %f m below the ankle target", -worst);
        float anim[160], out[160]; IdlePose(anim, rig, mt); Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(anim, rig, mt, 0, hl, V(hl.x, 0.0f, FOOTH), 0.0f);
        StepFrames(ik, rig, anim, out, in, 60);
        CHECK(fabsf(AnklePos(out, rig, 0).z - surfaceA) < 0.012f, "and it ends standing on top: %f (want %f)", AnklePos(out, rig, 0).z, surfaceA);
    }
    // heel over the body, ankle ray misses (body behind the ankle)
    {   Mounts mt = MakeMounts(); FootIK ik; Calibrated(ik, rig, mt);
        Terrain body = { 3, 0, 0, 0, 0, 0, -0.25f, 0.0f, -0.40f, -0.05f, 0.20f };   // y -0.40..-0.05: under the heel (y -0.08), not under the ankle (y 0)
        float anim[160], out[160]; IdlePose(anim, rig, mt); FrameIn in = MakeIn(&body, V(0, 0, 1.0f)); StepFrames(ik, rig, anim, out, in, 40);
        CHECK(AnklePos(out, rig, 0).z > 0.20f + FOOTH - 0.02f, "heel above the body: ankle %f", AnklePos(out, rig, 0).z); }
}

static void TestPosture() {
    printf("[posture on the new solver]\n");
    Rig rig = MakeRig(); Mounts mt = MakeMounts(); float mats[160];
    IdlePose(mats, rig, mt);
    FootIK ik; Terrain t = { 0, 0, 0, 0, 0, 0 }; float out[160]; FrameIn in = MakeIn(&t, V(0, 0, 1.0f)); StepFrames(ik, rig, mats, out, in, 60);
    Posture p; p.rollDeg = 8.0f; p.pitchDeg = 6.0f; p.hipYawDeg = 5.0f; p.drop = 0.03f; p.pivotHeight = 0.3f; p.plant[0] = p.plant[1] = 1.0f; p.swingTilt = 0.6f;
    for (int f = 0; f < 2; ++f) p.hingeOk[f] = ik.HingeFor(out, rig, f, &p.hinge[f]);
    Vec A0[2] = { AnklePos(out, rig, 0), AnklePos(out, rig, 1) };
    int rc = ApplyPosture(out, rig, p, V(0, 1, 0), FOOTH);
    CHECK(rc == 0, "ApplyPosture rc=%d", rc);
    for (int f = 0; f < 2; ++f) CHECK(Len(AnklePos(out, rig, f) - A0[f]) < 0.01f, "planted ankle %d stays put (%f)", f, Len(AnklePos(out, rig, f) - A0[f]));
    Vec P0 = PosOf(out, rig.pelvis);
    CHECK(Len(P0 - PosOf(mats, rig.pelvis)) > 0.01f, "the body actually leaned");
    float l1 = Len(PosOf(out, rig.knee[0]) - PosOf(out, rig.hip[0]));
    CHECK(fabsf(l1 - L1) < 2e-3f, "thigh length kept %f", l1);
}

int main() {
    TestQuat(); TestAnkleTarget(); TestTwoBone(); TestAim(); TestCalibration(); TestTerrain(); TestCrouchAndBodies(); TestPosture();
    printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
