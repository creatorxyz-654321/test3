// v15 offline tests: g++ -std=c++17 -O1 -I.. -o test_v15 test_v15.cpp && ./test_v15
// [1] the swing-leg restore (FK blend) never distorts a leg: bone lengths exact, knee flexion between current and animated, knee direction
//     does not jump, also with mirrored (det<0) bones; compared with the v14.4 per-bone lerp it replaces.
// [2] corpse acceptance rules (dead ped that came out of a vehicle).  [3] A/D steering math + slope lean.
#include "../mm_footik.h"
#include <stdlib.h>
#include <stdio.h>
using namespace mmleg;
using namespace mmik;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { ++g_fail; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)
static float Rnd(float a, float b) { return a + (b - a) * (rand() / (float)RAND_MAX); }
enum { PELV = 0, HL, KL, AL, TL, HR, KR, AR, TR, SPINE, NUM };
static const int PARENT[NUM] = { -1, 0, 1, 2, 3, 0, 5, 6, 7, 0 };
static M3 RotAxis(Vec ax, float a) {
    ax = Norm(ax); float c = cosf(a), s = sinf(a), t = 1 - c; M3 R;
    R.r[0][0] = t*ax.x*ax.x + c;      R.r[0][1] = t*ax.x*ax.y - s*ax.z; R.r[0][2] = t*ax.x*ax.z + s*ax.y;
    R.r[1][0] = t*ax.x*ax.y + s*ax.z; R.r[1][1] = t*ax.y*ax.y + c;      R.r[1][2] = t*ax.y*ax.z - s*ax.x;
    R.r[2][0] = t*ax.x*ax.z - s*ax.y; R.r[2][1] = t*ax.y*ax.z + s*ax.x; R.r[2][2] = t*ax.z*ax.z + c;
    return R;
}
static M3 Ident() { M3 R; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) R.r[i][j] = (i == j) ? 1.0f : 0.0f; return R; }
static const float LT = 0.455f, LC = 0.483f;
// one leg built by FK: thigh world rotation Wt, knee flexion (deg), foot pitch. Bone local -Z points along the bone.
struct Leg { M3 W[4]; Vec P[4]; };
static Leg BuildLeg(Vec hip, M3 Wt, float kneeDeg, float footPitchDeg, bool mirror) {
    Leg L; L.W[0] = Wt; L.P[0] = hip;
    Vec k = hip + M3Apply(Wt, V(0, 0, -LT)); L.P[1] = k;
    M3 Lk = RotAxis(V(1, 0, 0), -(180.0f - kneeDeg) * 0.01745329f);
    L.W[1] = M3Mul(Wt, Lk); L.P[2] = k + M3Apply(L.W[1], V(0, 0, -LC));
    M3 Lf = RotAxis(V(1, 0, 0), footPitchDeg * 0.01745329f);
    L.W[2] = M3Mul(L.W[1], Lf); L.P[3] = L.P[2] + M3Apply(L.W[2], V(0, 0.15f, -0.07f));
    L.W[3] = L.W[2];
    if (mirror) for (int j = 0; j < 4; ++j) for (int i = 0; i < 3; ++i) L.W[j].r[i][2] = -L.W[j].r[i][2];
    return L;
}
static void Put(float* m, int bone, const M3& W, Vec p) {
    M3ToBone(m + bone * 16, W);
    m[bone*16+3] = m[bone*16+7] = m[bone*16+11] = 0; m[bone*16+15] = 1;
    m[bone*16+12] = p.x; m[bone*16+13] = p.y; m[bone*16+14] = p.z;
}
static void Fill(float* m, const Leg& l) { Put(m, HL, l.W[0], l.P[0]); Put(m, KL, l.W[1], l.P[1]); Put(m, AL, l.W[2], l.P[2]); Put(m, TL, l.W[3], l.P[3]); }
static float KneeDeg(const float* m) { Vec H = PosOf(m, HL), K = PosOf(m, KL), A = PosOf(m, AL); return acosf(Clampf(Dot(Norm(H - K), Norm(A - K)), -1, 1)) * 57.29578f; }
static Rig MakeRig() { Rig r; r.num = NUM; r.parent = PARENT; r.pelvis = PELV; r.hip[0] = HL; r.knee[0] = KL; r.ankle[0] = AL; r.toe[0] = TL; r.hip[1] = HR; r.knee[1] = KR; r.ankle[1] = AR; r.toe[1] = TR; return r; }

// the v14.2-v14.4 per-bone lerp, kept here only to show what it did
static void OldRestore(float* mats, const LegSnap& s, float k) {
    int f = 0; int h = s.idx[f][0]; Vec nowH = PosOf(mats, h); Vec was = V(s.m[f][0][12], s.m[f][0][13], s.m[f][0][14]); Vec delta = nowH - was;
    for (int j = 0; j < s.n[f]; ++j) {
        float* cur = mats + s.idx[f][j] * 16; const float* an = s.m[f][j];
        BlendOrthoRows(cur, cur, an, k); Vec ap = V(an[12], an[13], an[14]) + delta;
        cur[12] = cur[12] * (1 - k) + ap.x * k; cur[13] = cur[13] * (1 - k) + ap.y * k; cur[14] = cur[14] * (1 - k) + ap.z * k;
    }
}

// measurement helpers of the removed v14.4 bend watchdog, kept here only for the restore test
struct LegPose { float knee[2]; Vec pole[2]; bool ok; };
inline void MeasureLegs(LegPose& o, const float* mats, const Rig& rig) {
    o.ok = false;
    if (rig.num > 64) return;
    for (int f = 0; f < 2; ++f) {
        Vec H = PosOf(mats, rig.hip[f]), K = PosOf(mats, rig.knee[f]), A = PosOf(mats, rig.ankle[f]);
        Vec u = Norm(H - K), v = Norm(A - K);
        float d = Clampf(Dot(u, v), -1.0f, 1.0f);
        o.knee[f] = acosf(d) * 57.29578f;
        Vec ha = A - H; float L = Len(ha);
        Vec pk = V(0, 0, 0);
        if (L > 1e-4f) { Vec hn = ha * (1.0f / L); Vec hk = K - H; pk = hk - hn * Dot(hk, hn); }
        o.pole[f] = pk;
    }
    o.ok = true;
}
// angle (deg) between two knee-direction vectors; 0 when either is too small to mean anything (a straight leg has no direction)
inline float PoleAngleDeg(Vec a, Vec b) {
    float la = Len(a), lb = Len(b);
    if (la < 0.03f || lb < 0.03f) return 0.0f;
    return acosf(Clampf(Dot(a, b) / (la * lb), -1.0f, 1.0f)) * 57.29578f;
}

int main() {
    srand(7); Rig rig = MakeRig();
    printf("=== v15 tests ===\n[1] swing-leg restore: random legs, random body rotation, random keep\n");
    float worstLenNew = 0, worstLenOld = 0, worstKneeOutNew = 0, worstKneeOutOld = 0, worstPoleNew = 0, worstPoleOld = 0; int N = 4000;
    for (int it = 0; it < N; ++it) {
        bool mirror = (it & 1) != 0;
        float knee = Rnd(55, 150);
        M3 Wt = M3Mul(RotAxis(V(0, 0, 1), Rnd(-0.6f, 0.6f)), RotAxis(V(1, 0, 0), Rnd(-1.3f, 0.9f)));
        Vec hip = V(Rnd(-1, 1), Rnd(-1, 1), 1.0f);
        Leg an = BuildLeg(hip, Wt, knee, Rnd(-30, 40), mirror);
        float m[NUM * 16]; memset(m, 0, sizeof m);
        Fill(m, an); Put(m, PELV, Ident(), hip + V(0.1f, 0, 0.05f));
        LegSnap snap; SnapLegs(snap, m, rig); LegPose A; MeasureLegs(A, m, rig);
        // "current": body rotated about a point (lean / hip yaw) AND the knee changed by IK
        M3 Bq = M3Mul(RotAxis(V(0, 0, 1), Rnd(-0.3f, 0.3f)), M3Mul(RotAxis(V(1, 0, 0), Rnd(-0.5f, 0.5f)), RotAxis(V(0, 1, 0), Rnd(-0.35f, 0.35f))));
        Vec piv = hip + V(Rnd(-.3f, .3f), Rnd(-.3f, .3f), Rnd(-0.9f, 0));
        float kneeCur = knee + Rnd(-35, 35); if (kneeCur < 30) kneeCur = 30; if (kneeCur > 175) kneeCur = 175;
        Leg cu = BuildLeg(piv + M3Apply(Bq, hip - piv), M3Mul(Bq, Wt), kneeCur, Rnd(-30, 40), mirror);
        float mc[NUM * 16]; memcpy(mc, m, sizeof m); Fill(mc, cu);
        float memc[NUM * 16]; memcpy(memc, mc, sizeof mc); LegPose Cur; MeasureLegs(Cur, memc, rig);
        float kp = Rnd(0.05f, 1.0f); float keep[2] = { kp, 0 };
        float mo[NUM * 16]; memcpy(mo, mc, sizeof mc);
        RestoreSwingLegs(mc, rig, snap, keep, 0);
        OldRestore(mo, snap, kp);
        float fc = KneeDeg(mc), fo = KneeDeg(mo);
        float lo = fminf(KneeDeg(m), KneeDeg(memc)) - 0.6f, hi = fmaxf(KneeDeg(m), KneeDeg(memc)) + 0.6f;
        float outN = fc < lo ? lo - fc : (fc > hi ? fc - hi : 0), outO = fo < lo ? lo - fo : (fo > hi ? fo - hi : 0);
        auto len = [&](float* mm) { float e = 0; for (int j = 1; j < 4; ++j) { int b = HL + j, pb = HL + j - 1; float d = Len(PosOf(mm, b) - PosOf(mm, pb)); float d0 = Len(PosOf(m, b) - PosOf(m, pb)); e = fmaxf(e, fabsf(d - d0)); } return e; };
        worstLenNew = fmaxf(worstLenNew, len(mc)); worstLenOld = fmaxf(worstLenOld, len(mo));
        worstKneeOutNew = fmaxf(worstKneeOutNew, outN); worstKneeOutOld = fmaxf(worstKneeOutOld, outO);
        LegPose Fn, Fo; MeasureLegs(Fn, mc, rig); MeasureLegs(Fo, mo, rig);
        float bound = fmaxf(PoleAngleDeg(A.pole[0], Cur.pole[0]), 1.0f) + 3.0f;
        float pn = fmaxf(PoleAngleDeg(A.pole[0], Fn.pole[0]), PoleAngleDeg(Cur.pole[0], Fn.pole[0]));
        float po = fmaxf(PoleAngleDeg(A.pole[0], Fo.pole[0]), PoleAngleDeg(Cur.pole[0], Fo.pole[0]));
        if (KneeDeg(m) < 165 && kneeCur < 165) { worstPoleNew = fmaxf(worstPoleNew, pn > bound ? pn - bound : 0); worstPoleOld = fmaxf(worstPoleOld, po > bound ? po - bound : 0); }
        if (!Finite(PosOf(mc, AL).x)) { CHECK(false, "NaN"); break; }
    }
    printf("  worst bone-length change: new %.5f m   old per-bone lerp %.4f m\n", worstLenNew, worstLenOld);
    printf("  worst knee flexion OUTSIDE [current, animated]: new %.2f deg   old %.1f deg\n", worstKneeOutNew, worstKneeOutOld);
    printf("  worst knee-direction jump beyond the two inputs: new %.1f deg   old %.1f deg\n", worstPoleNew, worstPoleOld);
    CHECK(worstLenNew < 2e-4f, "bone lengths changed %.5f", worstLenNew);
    CHECK(worstKneeOutNew < 1.0f, "knee flexion left the [current,animated] range by %.2f", worstKneeOutNew);
    CHECK(worstPoleNew < 12.0f, "knee direction jumped %.1f deg", worstPoleNew);
    {   // endpoints
        Leg an = BuildLeg(V(0, 0, 1), RotAxis(V(1, 0, 0), -0.4f), 90, 10, false); float m[NUM * 16]; memset(m, 0, sizeof m); Fill(m, an); Put(m, PELV, Ident(), V(0, 0, 1));
        LegSnap snap; SnapLegs(snap, m, rig); Leg cu = BuildLeg(V(0.2f, 0, 0.95f), RotAxis(V(1, 0, 0), 0.2f), 120, -5, false); float mc[NUM * 16]; memcpy(mc, m, sizeof m); Fill(mc, cu);
        float k1[2] = { 1, 0 }; float a1[NUM * 16]; memcpy(a1, mc, sizeof mc); RestoreSwingLegs(a1, rig, snap, k1, 0);
        Vec exp = PosOf(m, AL) + (PosOf(mc, HL) - PosOf(m, HL)); float err = Len(PosOf(a1, AL) - exp);
        CHECK(err < 1e-3f, "keep=1 must give the animated leg at the new hip (err %.4f)", err);
        float k0[2] = { 0, 0 }; float a0[NUM * 16]; memcpy(a0, mc, sizeof mc); RestoreSwingLegs(a0, rig, snap, k0, 0); CHECK(memcmp(a0, mc, sizeof mc) == 0, "keep=0 changed the pose");
        float kh[2] = { 0.005f, 0 }; float ah[NUM * 16]; memcpy(ah, mc, sizeof mc); RestoreSwingLegs(ah, rig, snap, kh, 0); CHECK(memcmp(ah, mc, sizeof mc) == 0, "keep<0.01 changed the pose");
        float kn[2] = { NAN, 7 }; RestoreSwingLegs(mc, rig, snap, kn, 0);
        printf("  endpoints OK: keep=1 -> animated leg (err %.4f m), keep=0 -> untouched, NaN keep survived\n", err);
    }
    printf("[2] corpse acceptance (dead ped that came out of a vehicle)\n");
    CHECK(CorpseReject(true, false, 0.2f, 0.05f, 99) == 0, "plain corpse rejected");
    CHECK(CorpseReject(true, true, 0.5f, 0.05f, 2.4f) == 0, "dead + vehicle pointer + lying (ejected) must be accepted (v14 skipped it)");
    CHECK(CorpseReject(true, true, 3.0f, -0.10f, 0.9f) == 0, "ejected body sliding 3 m from its ped position rejected");
    CHECK(CorpseReject(true, true, 0.2f, 0.62f, 0.5f) == 3, "dead body still upright in its seat must be left to the car's collision");
    CHECK(CorpseReject(false, true, 0.2f, 0.62f, 0.5f) == 2, "living seated ped accepted as ground");
    CHECK(CorpseReject(false, false, 0.2f, 0.05f, 9) == 0, "knocked-down ped (lying) rejected");
    CHECK(CorpseReject(true, false, 4.0f, 0.0f, 9) == 1, "stale matrices accepted");
    printf("  ok\n");
    printf("[3] A/D steering + slope lean\n");
    {
        steer::Cfg c; float ax = 0; float sp = 6.0f;
        for (int i = 0; i < 40; ++i) ax = steer::SmoothAxis(ax, 1.0f, 0.016f, c);
        steer::Out o = steer::Intent(ax, sp, c);
        printf("  A held 0.64 s at sprint: axis %.2f -> roll %.1f hip %.1f torso %.1f head %.1f deg\n", ax, o.roll, o.hipYaw, o.torsoYaw, o.headYaw);
        CHECK(ax > 0.95f && o.roll < -7.0f && o.hipYaw > 0 && o.headYaw > o.torsoYaw && o.torsoYaw > o.hipYaw, "head must lead torso must lead hips; left turn banks left");
        steer::Out od = steer::Intent(-ax, sp, c); CHECK(od.roll > 7.0f && od.hipYaw < 0, "D mirrors A");
        for (int i = 0; i < 60; ++i) ax = steer::SmoothAxis(ax, 0.0f, 0.016f, c);
        CHECK(fabsf(ax) < 0.02f, "axis did not release");
        steer::Out os = steer::Intent(1.0f, 0.0f, c); CHECK(fabsf(os.roll) < 1e-4f && os.headYaw > 5.0f, "standing: no banking, head still leads");
        CHECK(steer::LagLimit(0.5f, 1.5f, 360.0f, c) == 360.0f && steer::LagLimit(6.0f, 1.5f, 360.0f, c) > 17.0f && steer::LagLimit(2.0f, 1.5f, 360.0f, c) < 10.0f, "lag limit speed ramp");
        float a2 = 0, mx = 0; for (int i = 0; i < 20; ++i) { a2 = steer::SmoothAxis(a2, i < 4 ? 1.0f : 0.0f, 0.016f, c); mx = fmaxf(mx, a2); }
        CHECK(mx <= 1.0f && a2 >= 0.0f, "overshoot");
        SlopeLean up = SlopeLeanFrom(0.5f, -0.5f, 0, 0, 0.5f, 0.5f, 0.3f, 0.35f, 18.0f, 4.0f);   // 45 deg uphill
        SlopeLean dn = SlopeLeanFrom(-0.5f, 0.5f, 0, 0, 0.5f, 0.5f, 0.3f, 0.35f, 18.0f, 4.0f);
        SlopeLean sd = SlopeLeanFrom(0, 0, 0.3f, -0.3f, 0.5f, 0.5f, 0.3f, 0.35f, 18.0f, 4.0f);   // ground rises to the right
        SlopeLean st = SlopeLeanFrom(0.5f, -0.5f, 0, 0, 0.5f, 0.5f, 0.3f, 0.35f, 18.0f, 0.0f);
        printf("  45 deg uphill pitch %.1f, downhill %.1f, rising to the right roll %.1f, standing %.1f\n", up.pitchDeg, dn.pitchDeg, sd.rollDeg, st.pitchDeg);
        CHECK(up.pitchDeg > 15 && up.pitchDeg <= 18.0f && dn.pitchDeg < -9 && dn.pitchDeg > -18 && sd.rollDeg > 3 && fabsf(st.pitchDeg) < 0.01f, "slope lean values / signs");
        SlopeLean nn = SlopeLeanFrom(NAN, 0, 0, 0, 0.5f, 0.5f, 0.3f, 0.35f, 18.0f, 4.0f); CHECK(nn.pitchDeg == 0 && nn.rollDeg == 0, "NaN");
    }
    printf("\nFAILED CHECKS: %d\n", g_fail);
    return g_fail ? 1 : 0;
}
