// tools/test_footik_regress.cpp -- proves that normal-sized skeletons (CJ, every ordinary ped skin) are BIT-FOR-BIT unaffected by the oversized-skin profile.
// Dumps every bone matrix + the controller state after many scenarios (flat, stairs, slope, rolling ground, walking over a step, cold start, scale 0.85 .. 1.2)
// as raw float bits. Build it against two copies of mm_footik.h / mm_legmatch.h (the old and the new one) and compare the two outputs:
//   g++ -std=c++17 -O1 -I<old dir> tools/test_footik_regress.cpp -o regress_old && ./regress_old > old.txt
//   g++ -std=c++17 -O1 -I<new dir> tools/test_footik_regress.cpp -o regress_new && ./regress_new > new.txt
//   cmp old.txt new.txt && echo IDENTICAL
// (uses only members that exist in both versions)
#include "mm_footik.h"
#include <stdio.h>
#include <stdlib.h>
using namespace mmik;
static unsigned s_seed = 4242u;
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
static void BuildLeg(const Dim& D, float* mats, const Rig& rig, const Mounts& mt, int f, Vec hip, Vec ankle, float yaw) {
    Vec fwd = V(-sinf(yaw), cosf(yaw), 0.0f); Vec HA = ankle - hip; float d = Len(HA); Vec dir = HA * (1.0f / d);
    float a = (D.L1 * D.L1 - D.L2 * D.L2 + d * d) / (2.0f * d), h = sqrtf(fmaxf(0.0f, D.L1 * D.L1 - a * a));
    Vec back = fwd - dir * Dot(fwd, dir); back = Norm(back) * -1.0f; Vec knee = hip + dir * a + back * h;
    Vec d1 = Norm(knee - hip), d2 = Norm(ankle - knee); Vec hinge = Norm(Cross(d2, d1)); Vec zth = Cross(hinge, d1), zca = Cross(hinge, d2);
    PutBone(mats, rig.hip[f], M3Mul(Cols(hinge, d1, zth), mt.thigh[f]), hip); PutBone(mats, rig.knee[f], M3Mul(Cols(hinge, d2, zca), mt.calf[f]), knee);
    PutBone(mats, rig.ankle[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle); PutBone(mats, rig.toe[f], M3Mul(RotZ(yaw), mt.foot[f]), ankle + fwd * (0.16f * D.S) + V(0, 0, -0.04f * D.S));
}
static void IdlePose(const Dim& D, float* mats, const Rig& rig, const Mounts& mt, float yaw, float g, float rootY) {
    for (int i = 0; i < 16 * rig.num; ++i) mats[i] = 0.0f; M3 I = RotZ(yaw); Vec right = M3Apply(I, V(1, 0, 0)); Vec pel = V(0, rootY, g + 0.88f * D.S);
    PutBone(mats, rig.pelvis, I, pel); PutBone(mats, 9, I, pel + V(0, 0, 0.2f * D.S));
    Vec hipL = pel - right * (0.09f * D.S), hipR = pel + right * (0.09f * D.S);
    BuildLeg(D, mats, rig, mt, 0, hipL, V(hipL.x, hipL.y, g + D.FH), yaw); BuildLeg(D, mats, rig, mt, 1, hipR, V(hipR.x, hipR.y, g + D.FH), yaw);
}
struct Terrain { int kind; float stepY, stepH, slope, amp, len; };
static bool GroundImpl(void* ctx, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) {
    const Terrain* t = (const Terrain*)ctx; float gz = 0.0f; *nx = 0; *ny = 0; *nz = 1.0f;
    if (t->kind == 1) { if (y > t->stepY) gz = t->stepH; }
    else if (t->kind == 2) { gz = t->slope * x; Vec n = Norm(V(-t->slope, 0.0f, 1.0f)); *nx = n.x; *ny = n.y; *nz = n.z; }
    else if (t->kind == 4) { gz = t->amp * sinf(x / t->len) * sinf(y / t->len); Vec n = Norm(V(-t->amp / t->len * cosf(x / t->len) * sinf(y / t->len), -t->amp / t->len * sinf(x / t->len) * cosf(y / t->len), 1.0f)); *nx = n.x; *ny = n.y; *nz = n.z; }
    if (gz > zTop || gz < zBottom) return false; *z = gz; return true;
}
static bool GroundNoNormal(void* ctx, float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) { bool r = GroundImpl(ctx, x, y, zTop, zBottom, z, nx, ny, nz); *nz = 0.0f; return r; }
static unsigned long long g_hash = 1469598103934665603ULL; static int g_lines = 0;
static void Mix(const void* p, int n) { const unsigned char* b = (const unsigned char*)p; for (int i = 0; i < n; ++i) { g_hash ^= b[i]; g_hash *= 1099511628211ULL; } }
static void Dump(const char* tag, int frame, const float* m, int n, const FootIK& ik) {
    Mix(m, n * 16 * 4);
    float st[12] = { ik.masterW, ik.pelvisZ, ik.leg[0].plant, ik.leg[1].plant, ik.leg[0].shift.z, ik.leg[1].shift.z, ik.leg[0].minZ, ik.leg[1].minZ, ik.cal.footHeight, ik.cal.toeHeight, ik.SwingKeep(0, 0.6f), ik.SwingKeep(1, 0.6f) };
    Mix(st, sizeof st);
    if ((frame % 20) == 0) { printf("%s f%03d hash=%016llx pelvisZ=%08x plant=%08x/%08x fh=%08x\n", tag, frame, g_hash, *(unsigned*)&ik.pelvisZ, *(unsigned*)&ik.leg[0].plant, *(unsigned*)&ik.leg[1].plant, *(unsigned*)&ik.cal.footHeight); ++g_lines; }
}
static void Run(const char* tag, const Dim& D, const Rig& rig, const Mounts& mt, Terrain* t, GroundFn gf, int mode, int frames, bool calibrate, float g0, float rootY) {
    FootIK ik; FrameIn in; in.dt = 1.0f / 60.0f; in.rootPos = V(0, rootY, g0 + 1.0f); in.rootSpeed = (mode == 3) ? 1.5f : 0.0f; in.allowed = true; in.ground = gf; in.gctx = t; in.groundRoot = 0;
    if (calibrate) { Terrain fl = { 0, 0, 0, 0, 0, 0 }; float idle[160], tmp[160]; IdlePose(D, idle, rig, mt, 0, 0, 0); FrameIn fi = in; fi.rootPos = V(0, 0, 1.0f); fi.ground = GroundImpl; fi.gctx = &fl; for (int i = 0; i < 80; ++i) { memcpy(tmp, idle, sizeof idle); ik.Update(tmp, rig, fi); ik.Apply(tmp, rig); } }
    for (int i = 0; i < frames; ++i) {
        float anim[160]; IdlePose(D, anim, rig, mt, 0.3f, g0, rootY);
        if (mode == 1) { Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(D, anim, rig, mt, 0, hl, V(hl.x, 0.45f * D.S, g0 + D.FH), 0.3f); }                                   // one foot forward on the step
        if (mode == 3) { float ph = (float)i / (float)frames; float up = (ph < 0.8f) ? 0.25f * D.S * sinf(ph / 0.8f * 3.14159f) : 0.0f; Vec hl = PosOf(anim, rig.hip[0]); BuildLeg(D, anim, rig, mt, 0, hl, V(hl.x, (-0.35f + 0.55f * ph) * D.S, g0 + D.FH + up), 0.3f); }
        float out[160]; memcpy(out, anim, sizeof anim); ik.Update(out, rig, in); ik.Apply(out, rig);
        Dump(tag, i, out, rig.num, ik);
    }
}
int main() {
    Rig rig = MakeRig(); const float scales[] = { 0.85f, 0.95f, 1.0f, 1.0f, 1.08f, 1.2f, 1.24f };
    for (unsigned k = 0; k < sizeof(scales) / sizeof(scales[0]); ++k) {
        Dim D = MakeDim(scales[k]); Mounts mt = MakeMounts(); char tag[64];
        Terrain flat = { 0, 0, 0, 0, 0, 0 }, step = { 1, 0.35f * D.S, 0.15f * D.S, 0, 0, 0 }, sl = { 2, 0, 0, 0.45f, 0, 0 }, roll = { 4, 0, 0, 0, 0.14f * D.S, 0.5f * D.S }, hi = { 1, 0.0f, 0.2f * D.S, 0, 0, 0 };
        snprintf(tag, sizeof tag, "S%.2f flat", D.S);   Run(tag, D, rig, mt, &flat, GroundImpl, 0, 100, true, 0, 0);
        snprintf(tag, sizeof tag, "S%.2f stairs", D.S); Run(tag, D, rig, mt, &step, GroundImpl, 1, 140, true, 0, 0.3f * D.S);
        snprintf(tag, sizeof tag, "S%.2f slope", D.S);  Run(tag, D, rig, mt, &sl, GroundImpl, 0, 140, true, 0, 0);
        snprintf(tag, sizeof tag, "S%.2f cold slope", D.S); Run(tag, D, rig, mt, &sl, GroundImpl, 0, 200, false, 0, 0);
        snprintf(tag, sizeof tag, "S%.2f nonormal", D.S); Run(tag, D, rig, mt, &sl, GroundNoNormal, 0, 140, true, 0, 0);
        snprintf(tag, sizeof tag, "S%.2f rolling", D.S); Run(tag, D, rig, mt, &roll, GroundImpl, 0, 160, true, 0, 0);
        snprintf(tag, sizeof tag, "S%.2f downhill", D.S); Run(tag, D, rig, mt, &hi, GroundImpl, 0, 140, true, 0.2f * D.S, 0.6f * D.S);
        snprintf(tag, sizeof tag, "S%.2f walkstep", D.S); Run(tag, D, rig, mt, &step, GroundImpl, 3, 160, true, 0, 0);
    }
    printf("TOTAL hash=%016llx lines=%d\n", g_hash, g_lines);
    return 0;
}
