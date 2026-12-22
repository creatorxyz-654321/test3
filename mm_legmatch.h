// =============================================================================
// mm_legmatch.h  --  MotionMatching v15.3: SDK-free maths shared by the lean / steering / turn / foot-IK stages
// =============================================================================
// No game / SDK dependencies (tools/test_*.cpp exercise it offline).
//
// What lives here:
//   * Vec / M3 / Q4 helpers and the RenderWare bone-matrix helpers (RotateBones, SubtreeOf ...), the leg Rig description
//   * CorpseField / CorpseReject : dead bodies as capsules, so the foot rays can land on them
//   * steer::  : A / D steering intent          tip:: : turn-in-place model          SlopeLeanFrom : lean into hills
//
// v15.3: the whole v12 - v15.2 foot-IK controller (stance / foot lock / foot-matching database / landing prediction / hard floor / bend
// watchdog / LegIk / EnforceFloor) was removed. The foot IK is now mm_footik.h, a native port of ozz-animation's foot_ik sample
// (IKTwoBoneJob + IKAimJob + ankle target + pelvis offset).
// =============================================================================
#pragma once
#include <math.h>
#include <string.h>
#include <stdio.h>


namespace mmleg {

struct Vec { float x, y, z; };
inline Vec V(float x, float y, float z) { Vec r = { x, y, z }; return r; }
inline Vec operator+(Vec a, Vec b) { return V(a.x + b.x, a.y + b.y, a.z + b.z); }
inline Vec operator-(Vec a, Vec b) { return V(a.x - b.x, a.y - b.y, a.z - b.z); }
inline Vec operator*(Vec a, float k) { return V(a.x * k, a.y * k, a.z * k); }
inline float Dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec Cross(Vec a, Vec b) { return V(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
inline float Len(Vec a) { return sqrtf(Dot(a, a)); }
inline Vec Norm(Vec a) { float l = Len(a); return l > 1e-6f ? a * (1.0f / l) : V(0.0f, 0.0f, 1.0f); }
inline float Len2D(Vec a) { return sqrtf(a.x * a.x + a.y * a.y); }
inline Vec Norm2D(Vec a, Vec fallback) { float l = Len2D(a); return l > 1e-5f ? V(a.x / l, a.y / l, 0.0f) : fallback; }
inline float Clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float Smooth01(float t) { t = Clampf(t, 0.0f, 1.0f); return t * t * (3.0f - 2.0f * t); }
inline float Deadzone(float v, float dz) { return v > dz ? v - dz : (v < -dz ? v + dz : 0.0f); }
inline bool Finite(float v) { return v == v && v < 1e9f && v > -1e9f; }

// exponential approach with separate rate limits for rising / falling (units per second)
inline float Approach(float cur, float tgt, float tau, float upSpeed, float downSpeed, float dt) {
    float a = 1.0f - expf(-dt / (tau > 1e-4f ? tau : 1e-4f));
    float d = (tgt - cur) * a;
    float lim = (d > 0.0f ? upSpeed : downSpeed) * dt;
    if (d > lim) d = lim;
    if (d < -lim) d = -lim;
    return cur + d;
}

// ---------------------------------------------------------------------------------------------
// skeleton matrix helpers (RenderWare layout: 16 floats per bone, rows 0..2 = axes, row 3 = position)
// ---------------------------------------------------------------------------------------------
inline Vec PosOf(const float* mats, int i) { const float* m = mats + i * 16; return V(m[12], m[13], m[14]); }
inline void SetPos(float* mats, int i, Vec p) { float* m = mats + i * 16; m[12] = p.x; m[13] = p.y; m[14] = p.z; }

inline void RotateBones(float* mats, const bool* sel, int num, Vec pivot, Vec axis, float ang) {
    float c = cosf(ang), sn = sinf(ang);
    for (int i = 0; i < num; ++i) {
        if (!sel[i]) continue;
        float* m = mats + i * 16;
        for (int k = 0; k < 4; ++k) {
            Vec v = (k < 3) ? V(m[k * 4], m[k * 4 + 1], m[k * 4 + 2]) : V(m[12] - pivot.x, m[13] - pivot.y, m[14] - pivot.z);
            Vec r = v * c + Cross(axis, v) * sn + axis * (Dot(axis, v) * (1.0f - c));
            if (k < 3) { m[k * 4] = r.x; m[k * 4 + 1] = r.y; m[k * 4 + 2] = r.z; }
            else       { m[12] = r.x + pivot.x; m[13] = r.y + pivot.y; m[14] = r.z + pivot.z; }
        }
    }
}
inline void SubtreeOf(const int* parent, int num, int root, bool* sel) {
    for (int i = 0; i < num; ++i) sel[i] = (i == root) || (parent[i] >= 0 && sel[parent[i]]);
}

// ---------------------------------------------------------------------------------------------
// v14: CORPSE FIELD. A dead ped's collision model in SA is the upright standing capsule, NOT the lying body, so a vertical collision cast
// finds either nothing or a 1 m high ghost wall (bug screenshot 'foot IK does not work on dead bodies'). The adapter therefore builds
// the body from the corpse's own animated bones as a handful of capsules (torso, limbs, head) and this field answers the same
// 'highest surface under (x,y)' question the collision cast answers for the map.
// ---------------------------------------------------------------------------------------------
// v15.3.2: a capsule may have an ELLIPTIC cross-section (semi-axes ra along e1, rb along u x e1; ra == rb is the round capsule of v14).
// A lying torso is not round: it is ~0.38 m wide and ~0.23 m deep, so its height above the floor is 0.19 on its side and 0.115 on its back.
struct Capsule { Vec a, b; float r; Vec e1, e2; float ra, rb, rc; };
struct CorpseField {
    enum { MAXC = 480 };
    Capsule c[MAXC];
    int n;
    CorpseField() : n(0) {}
    void Clear() { n = 0; }
    void Add(Vec a, Vec b, float r) {
        if (n >= MAXC || !Finite(a.x + a.y + a.z + b.x + b.y + b.z) || r <= 0.0f) return;
        c[n].a = a; c[n].b = b; c[n].r = r; c[n].ra = c[n].rb = c[n].rc = r;
        Vec u = b - a; float L = Len(u);
        Vec t = fabsf(u.z) < 0.9f * (L > 1e-6f ? L : 1.0f) ? V(0, 0, 1) : V(1, 0, 0);
        c[n].e1 = Norm(Cross(t, L > 1e-6f ? u * (1.0f / L) : V(0, 0, 1)));
        c[n].e2 = Norm(Cross(L > 1e-6f ? u * (1.0f / L) : V(0, 0, 1), c[n].e1));
        ++n;
    }
    // elliptic section: ra along `across` (projected perpendicular to the axis), rb along the other perpendicular
    void AddEll(Vec a, Vec b, Vec across, float ra, float rb) {
        if (n >= MAXC || !Finite(a.x + a.y + a.z + b.x + b.y + b.z) || ra <= 0.0f || rb <= 0.0f) return;
        Vec ab = b - a; float L = Len(ab);
        if (L < 1e-5f) { Add(a, b, ra > rb ? ra : rb); return; }
        Vec u = ab * (1.0f / L);
        Vec e1 = across - u * Dot(across, u);
        if (Len(e1) < 1e-4f) { Add(a, b, ra > rb ? ra : rb); return; }
        e1 = Norm(e1);
        Capsule& k = c[n++];
        k.a = a; k.b = b; k.r = ra > rb ? ra : rb;
        k.e1 = e1; k.e2 = Norm(Cross(u, e1)); k.ra = ra; k.rb = rb; k.rc = ra < rb ? ra : rb;
    }
    // lowest point (z) of capsule i, a bit conservative
    float Bottom(int i) const {
        const Capsule& k = c[i];
        Vec u = k.b - k.a; float L = Len(u); if (L > 1e-6f) u = u * (1.0f / L);
        float h = sqrtf(k.ra * k.ra * k.e1.z * k.e1.z + k.rb * k.rb * k.e2.z * k.e2.z + k.rc * k.rc * u.z * u.z);
        float lo = k.a.z < k.b.z ? k.a.z : k.b.z;
        return lo - h;
    }
    void ShiftZ(int i, float dz) { c[i].a.z += dz; c[i].b.z += dz; }
    // Highest surface point of the union of capsules above the vertical line through (x,y), restricted to zBottom <= z <= zTop.
    // Outputs the surface normal at that point. Exact (end ellipsoids + elliptic cylinder side), no sampling.
    // For a point p = (x, y, z) the local coordinates are q1 = (p-a).e1/ra, q2 = (p-a).e2/rb, s = (p-a).u; all are affine in z, so the
    // surface equation is a quadratic in z and the larger root is the upper surface.
    bool Top(float x, float y, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) const {
        bool hit = false; float best = -1e30f; Vec bn = V(0, 0, 1);
        for (int i = 0; i < n; ++i) {
            const Capsule& k = c[i];
            Vec ab = k.b - k.a; float L = Len(ab);
            Vec u = L > 1e-6f ? ab * (1.0f / L) : V(0, 0, 1);
            // coefficients of q1, q2, s as  (p0 + z * pz)
            const float ia2 = 1.0f / (k.ra * k.ra), ib2 = 1.0f / (k.rb * k.rb);
            // end ellipsoids (semi-axes ra, rb, rc)
            for (int e = 0; e < 2; ++e) {
                Vec P = e ? k.b : k.a;
                const float dx = x - P.x, dy = y - P.y;
                const float p1 = dx * k.e1.x + dy * k.e1.y - P.z * k.e1.z, p2 = dx * k.e2.x + dy * k.e2.y - P.z * k.e2.z, p3 = dx * u.x + dy * u.y - P.z * u.z;
                const float ic2 = 1.0f / (k.rc * k.rc);
                const float A = k.e1.z * k.e1.z * ia2 + k.e2.z * k.e2.z * ib2 + u.z * u.z * ic2;
                const float B = 2.0f * (p1 * k.e1.z * ia2 + p2 * k.e2.z * ib2 + p3 * u.z * ic2);
                const float C = p1 * p1 * ia2 + p2 * p2 * ib2 + p3 * p3 * ic2 - 1.0f;
                if (A < 1e-9f) continue;
                const float disc = B * B - 4.0f * A * C;
                if (disc < 0.0f) continue;
                const float zz = (-B + sqrtf(disc)) / (2.0f * A);
                if (zz > zTop || zz < zBottom || zz <= best) continue;
                const float q1 = (p1 + zz * k.e1.z), q2 = (p2 + zz * k.e2.z), q3 = (p3 + zz * u.z);
                Vec g = k.e1 * (q1 * ia2) + k.e2 * (q2 * ib2) + u * (q3 * ic2);
                best = zz; bn = Norm(g); hit = true;
            }
            // elliptic cylinder side, 0 <= s <= L
            if (L < 1e-4f) continue;
            {
                const float p1 = (x - k.a.x) * k.e1.x + (y - k.a.y) * k.e1.y - k.a.z * k.e1.z;
                const float p2 = (x - k.a.x) * k.e2.x + (y - k.a.y) * k.e2.y - k.a.z * k.e2.z;
                const float A = k.e1.z * k.e1.z * ia2 + k.e2.z * k.e2.z * ib2;
                if (A < 1e-9f) continue;                                 // vertical axis: only the caps matter
                const float B = 2.0f * (p1 * k.e1.z * ia2 + p2 * k.e2.z * ib2);
                const float C = p1 * p1 * ia2 + p2 * p2 * ib2 - 1.0f;
                const float disc = B * B - 4.0f * A * C;
                if (disc < 0.0f) continue;
                const float zz = (-B + sqrtf(disc)) / (2.0f * A);
                if (zz > zTop || zz < zBottom || zz <= best) continue;
                const float s = (x - k.a.x) * u.x + (y - k.a.y) * u.y + (zz - k.a.z) * u.z;
                if (s < 0.0f || s > L) continue;
                const float q1 = (p1 + zz * k.e1.z), q2 = (p2 + zz * k.e2.z);
                Vec g = k.e1 * (q1 * ia2) + k.e2 * (q2 * ib2);
                best = zz; bn = Norm(g); hit = true;
            }
        }
        if (!hit) return false;
        if (bn.z < 0.0f) bn = bn * -1.0f;                                  // upper surface: the normal points up
        *z = best; *nx = bn.x; *ny = bn.y; *nz = bn.z;
        return true;
    }
    // The sole is not a point: the highest surface under any of 5 points of a disc of radius `rad` around (x, y). Stops a thin ridge (arm, calf,
    // the edge of the torso) that slips between the three IK rays from letting the foot sink. rad <= 0: plain Top().
    bool TopFoot(float x, float y, float rad, float zTop, float zBottom, float* z, float* nx, float* ny, float* nz) const {
        bool hit = Top(x, y, zTop, zBottom, z, nx, ny, nz);
        if (rad <= 0.0f) return hit;
        static const float ox[4] = { 1.0f, -1.0f, 0.0f, 0.0f }, oy[4] = { 0.0f, 0.0f, 1.0f, -1.0f };
        for (int i = 0; i < 4; ++i) {
            float zz, a, b, cc;
            if (Top(x + ox[i] * rad, y + oy[i] * rad, zTop, zBottom, &zz, &a, &b, &cc) && (!hit || zz > *z)) { *z = zz; *nx = a; *ny = b; *nz = cc; hit = true; }
        }
        return hit;
    }
};


// ---------------------------------------------------------------------------------------------
// v15.3.2: THE BODY MODEL. Built from the bone positions of a dead / lying ped (hierarchy node ids as everywhere else: 1 pelvis, 3 spine1, 4 upper
// torso, 5 neck, 6 head, 22/23/24/25 right arm, 32/33/34/35 left arm, 41..44 left leg, 51..54 right leg).
//   * torso / pelvis are ELLIPTIC (wide, shallow): the height of a lying torso depends on how it lies (v14 used round capsules: too high on the
//     back, too low on the side - the "sometimes high, sometimes sinking" bug),
//   * limbs taper (thigh 0.105 -> 0.085, calf 0.08 -> 0.06 ...), cut into three pieces each,
//   * a body lies ON something: every piece whose model bottom is at (or a little inside) the ground under it is moved so that it touches
//     that ground exactly. This removes any error of "bone line vs. real skin centre" for everything that rests on the floor.
// ---------------------------------------------------------------------------------------------
struct CorpseCfg {
    float chestHW = 0.19f, chestHD = 0.115f;      // half width (shoulder to shoulder) / half depth (chest to back)
    float waistHW = 0.16f, waistHD = 0.100f;
    float pelvisHW = 0.17f, pelvisHD = 0.110f;
    float limbScale = 1.0f;                       // all limb radii
    float headR = 0.105f;
    float lift = 0.0f;                            // m, added to the whole body (tuning)
    float bodyScale = 0.85f;                      // v15.3.3: all body thicknesses (torso depth / width, limb radii, head) x this. The v15.3.2 model was
                                                  // the bone line +- a full body width: CJ stood on an invisible layer 5-10 cm above the skin.
    float softSink = 0.045f;                      // m, v15.3.3: a foot sinks this far into a dead body (flesh gives way); applied by the ground probe
    float footprint = 0.04f;                      // m, radius of the sole disc the probes use (see CorpseField::TopFoot)
    int   anchor = 1;                             // 0 = no ground anchoring
    float anchorUp = 0.05f, anchorDown = 0.10f;   // a piece whose bottom is up to anchorUp above / anchorDown below the ground is put on it
    int   model = 2;                              // 1 = the v15 round-capsule model (A/B comparison), 2 = this one
};
struct BoneSet { Vec p[64]; bool have[64]; BoneSet() { memset(p, 0, sizeof p); memset(have, 0, sizeof have); } };
typedef bool (*GroundZFn)(void* ctx, float x, float y, float zRef, float* z);      // ground (no peds) under (x, y), searched around zRef

namespace body {
inline void Taper(CorpseField& f, Vec a, Vec b, float rA, float rB, int pieces, bool ell, Vec across, float rbA, float rbB) {
    for (int i = 0; i < pieces; ++i) {
        float t0 = (float)i / pieces, t1 = (float)(i + 1) / pieces, tm = 0.5f * (t0 + t1);
        Vec p0 = a + (b - a) * t0, p1 = a + (b - a) * t1;
        float r = rA + (rB - rA) * tm;
        if (ell) f.AddEll(p0, p1, across, r, rbA + (rbB - rbA) * tm);
        else f.Add(p0, p1, r);
    }
}
}

// Returns the number of pieces that were anchored to the ground. f receives the new capsules (existing ones are kept).
inline int BuildCorpse(CorpseField& f, const BoneSet& B, const CorpseCfg& cfg, GroundZFn gz, void* gctx) {
    const int first = f.n;
    const float bs = (cfg.model == 1) ? 1.0f : (cfg.bodyScale > 0.2f ? cfg.bodyScale : 0.2f);   // v15.3.3 overall thickness
    const float ls = cfg.limbScale * bs;
    #define HAVE(i) B.have[i]
    #define P(i) B.p[i]
    if (cfg.model == 1) {                                         // v15 reference model (round capsules, x1.15)
        struct Seg { int a, b; float r; };
        static const Seg segs[] = {
            { 1, 3, 0.14f }, { 3, 4, 0.15f }, { 4, 5, 0.07f }, { 5, 6, 0.09f }, { 41, 51, 0.10f },
            { 41, 42, 0.09f }, { 42, 43, 0.07f }, { 43, 44, 0.05f }, { 51, 52, 0.09f }, { 52, 53, 0.07f }, { 53, 54, 0.05f },
            { 22, 23, 0.055f }, { 23, 24, 0.045f }, { 24, 25, 0.04f }, { 32, 33, 0.055f }, { 33, 34, 0.045f }, { 34, 35, 0.04f },
            { 4, 22, 0.07f }, { 4, 32, 0.07f } };
        for (unsigned k = 0; k < sizeof(segs) / sizeof(segs[0]); ++k)
            if (HAVE(segs[k].a) && HAVE(segs[k].b)) f.Add(P(segs[k].a), P(segs[k].b), segs[k].r * 1.15f);
        if (HAVE(6)) f.Add(P(6), P(6) + V(0.0f, 0.0f, 0.02f), 0.11f);
    } else {
        // body "across" axis (left-right): hip to hip, else shoulder to shoulder
        Vec lat = V(0, 0, 0); bool haveLat = false;
        if (HAVE(41) && HAVE(51)) { lat = P(41) - P(51); haveLat = Len(lat) > 0.05f; }
        if (!haveLat && HAVE(32) && HAVE(22)) { lat = P(32) - P(22); haveLat = Len(lat) > 0.05f; }
        if (haveLat) lat = Norm(lat);
        // torso: pelvis -> spine1 (pelvis then waist radii), spine1 -> upper torso (chest)
        if (HAVE(1) && HAVE(3)) body::Taper(f, P(1), P(3), cfg.pelvisHW * bs, cfg.waistHW * bs, 2, haveLat, lat, cfg.pelvisHD * bs, cfg.waistHD * bs);
        if (HAVE(3) && HAVE(4)) body::Taper(f, P(3), P(4), cfg.waistHW * bs, cfg.chestHW * bs, 2, haveLat, lat, cfg.waistHD * bs, cfg.chestHD * bs);
        if (HAVE(41) && HAVE(51)) f.Add(P(41), P(51), 0.10f * ls);                         // hip block
        if (HAVE(4) && HAVE(5)) f.Add(P(4), P(5), 0.07f * ls);                              // neck
        if (HAVE(5) && HAVE(6)) f.Add(P(5), P(6), 0.095f * ls);
        if (HAVE(6)) f.Add(P(6), P(6) + V(0.0f, 0.0f, 0.02f), cfg.headR * bs);              // head
        const int leg[2][4] = { { 41, 42, 43, 44 }, { 51, 52, 53, 54 } };
        for (int s = 0; s < 2; ++s) {
            if (HAVE(leg[s][0]) && HAVE(leg[s][1])) body::Taper(f, P(leg[s][0]), P(leg[s][1]), 0.105f * ls, 0.085f * ls, 3, false, lat, 0, 0);
            if (HAVE(leg[s][1]) && HAVE(leg[s][2])) body::Taper(f, P(leg[s][1]), P(leg[s][2]), 0.08f * ls, 0.06f * ls, 3, false, lat, 0, 0);
            if (HAVE(leg[s][2]) && HAVE(leg[s][3])) f.Add(P(leg[s][2]), P(leg[s][3]), 0.055f * ls);
        }
        const int arm[2][4] = { { 22, 23, 24, 25 }, { 32, 33, 34, 35 } };
        for (int s = 0; s < 2; ++s) {
            if (HAVE(4) && HAVE(arm[s][0])) f.Add(P(4), P(arm[s][0]), 0.075f * ls);          // shoulder
            if (HAVE(arm[s][0]) && HAVE(arm[s][1])) body::Taper(f, P(arm[s][0]), P(arm[s][1]), 0.06f * ls, 0.05f * ls, 2, false, lat, 0, 0);
            if (HAVE(arm[s][1]) && HAVE(arm[s][2])) body::Taper(f, P(arm[s][1]), P(arm[s][2]), 0.05f * ls, 0.042f * ls, 2, false, lat, 0, 0);
            if (HAVE(arm[s][2]) && HAVE(arm[s][3])) f.Add(P(arm[s][2]), P(arm[s][3]), 0.045f * ls);
        }
    }
    #undef HAVE
    #undef P
    int anchored = 0;
    if (cfg.anchor && gz && cfg.model != 1 && f.n > first) {
        // the body lies on the ground: every piece resting on it is put on it exactly
        float g0 = 0.0f; const Vec ref = (B.have[1]) ? B.p[1] : f.c[first].a;
        if (gz(gctx, ref.x, ref.y, ref.z, &g0)) {
            for (int i = first; i < f.n; ++i) {
                const float bot = f.Bottom(i);
                if (bot > g0 + 0.30f) continue;                  // raised piece (arm in the air, bent knee): not resting
                Vec mid = (f.c[i].a + f.c[i].b) * 0.5f;
                float g;
                if (!gz(gctx, mid.x, mid.y, mid.z, &g)) continue;
                const float gap = bot - g;                       // > 0: model floats above the ground, < 0: model sinks into it
                if (gap <= cfg.anchorUp && gap >= -cfg.anchorDown) { f.ShiftZ(i, -gap); ++anchored; }
            }
        }
    }
    if (fabsf(cfg.lift) > 1e-5f) for (int i = first; i < f.n; ++i) f.ShiftZ(i, cfg.lift);
    return anchored;
}

struct Rig {
    int num;
    const int* parent;
    int pelvis;
    int hip[2], knee[2], ankle[2], toe[2];     // index 0 = left, 1 = right
};

struct M3 { float r[3][3]; };                       // COLUMN convention: world = R * local; columns = the bone axes
struct Q4 { float w, x, y, z; };
inline M3 M3FromBone(const float* m) {              // RenderWare rows = axes -> columns
    M3 R; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) R.r[j][i] = m[i * 4 + j]; return R;
}
inline void M3ToBone(float* m, const M3& R) { for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) m[i * 4 + j] = R.r[j][i]; }
inline M3 M3Mul(const M3& A, const M3& B) { M3 C; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) { float s = 0; for (int k = 0; k < 3; ++k) s += A.r[i][k] * B.r[k][j]; C.r[i][j] = s; } return C; }
inline M3 M3T(const M3& A) { M3 C; for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) C.r[i][j] = A.r[j][i]; return C; }
inline Vec M3Apply(const M3& A, Vec v) { return V(A.r[0][0] * v.x + A.r[0][1] * v.y + A.r[0][2] * v.z, A.r[1][0] * v.x + A.r[1][1] * v.y + A.r[1][2] * v.z, A.r[2][0] * v.x + A.r[2][1] * v.y + A.r[2][2] * v.z); }
inline float M3Det(const M3& A) {
    return A.r[0][0] * (A.r[1][1] * A.r[2][2] - A.r[1][2] * A.r[2][1]) - A.r[0][1] * (A.r[1][0] * A.r[2][2] - A.r[1][2] * A.r[2][0]) + A.r[0][2] * (A.r[1][0] * A.r[2][1] - A.r[1][1] * A.r[2][0]);
}
// Gram-Schmidt on the columns; returns false when degenerate. `flip` receives -1 when the input had a reflection (det < 0): the third column is
// then negated here and the caller multiplies it back at the end, so mirrored limb bones survive.
inline bool M3Ortho(M3& R, float* flip) {
    Vec c0 = V(R.r[0][0], R.r[1][0], R.r[2][0]), c1 = V(R.r[0][1], R.r[1][1], R.r[2][1]);
    float l0 = Len(c0); if (!(l0 > 1e-5f)) return false; c0 = c0 * (1.0f / l0);
    c1 = c1 - c0 * Dot(c1, c0); float l1 = Len(c1); if (!(l1 > 1e-5f)) return false; c1 = c1 * (1.0f / l1);
    Vec c2 = Cross(c0, c1);
    Vec o2 = V(R.r[0][2], R.r[1][2], R.r[2][2]);
    *flip = Dot(c2, o2) < 0.0f ? -1.0f : 1.0f;
    R.r[0][0] = c0.x; R.r[1][0] = c0.y; R.r[2][0] = c0.z; R.r[0][1] = c1.x; R.r[1][1] = c1.y; R.r[2][1] = c1.z; R.r[0][2] = c2.x; R.r[1][2] = c2.y; R.r[2][2] = c2.z;
    return true;
}
inline Q4 Q4FromM3(const M3& R) {
    Q4 q; float t = R.r[0][0] + R.r[1][1] + R.r[2][2];
    if (t > 0.0f) { float s = sqrtf(t + 1.0f) * 2.0f; q.w = 0.25f * s; q.x = (R.r[2][1] - R.r[1][2]) / s; q.y = (R.r[0][2] - R.r[2][0]) / s; q.z = (R.r[1][0] - R.r[0][1]) / s; }
    else if (R.r[0][0] > R.r[1][1] && R.r[0][0] > R.r[2][2]) { float s = sqrtf(1.0f + R.r[0][0] - R.r[1][1] - R.r[2][2]) * 2.0f; q.w = (R.r[2][1] - R.r[1][2]) / s; q.x = 0.25f * s; q.y = (R.r[0][1] + R.r[1][0]) / s; q.z = (R.r[0][2] + R.r[2][0]) / s; }
    else if (R.r[1][1] > R.r[2][2]) { float s = sqrtf(1.0f + R.r[1][1] - R.r[0][0] - R.r[2][2]) * 2.0f; q.w = (R.r[0][2] - R.r[2][0]) / s; q.x = (R.r[0][1] + R.r[1][0]) / s; q.y = 0.25f * s; q.z = (R.r[1][2] + R.r[2][1]) / s; }
    else { float s = sqrtf(1.0f + R.r[2][2] - R.r[0][0] - R.r[1][1]) * 2.0f; q.w = (R.r[1][0] - R.r[0][1]) / s; q.x = (R.r[0][2] + R.r[2][0]) / s; q.y = (R.r[1][2] + R.r[2][1]) / s; q.z = 0.25f * s; }
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z); if (n < 1e-9f) { q.w = 1; q.x = q.y = q.z = 0; return q; }
    q.w /= n; q.x /= n; q.y /= n; q.z /= n; return q;
}
inline M3 M3FromQ4(Q4 q) {
    M3 R; float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z, xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z, wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
    R.r[0][0] = 1 - 2 * (yy + zz); R.r[0][1] = 2 * (xy - wz);     R.r[0][2] = 2 * (xz + wy);
    R.r[1][0] = 2 * (xy + wz);     R.r[1][1] = 1 - 2 * (xx + zz); R.r[1][2] = 2 * (yz - wx);
    R.r[2][0] = 2 * (xz - wy);     R.r[2][1] = 2 * (yz + wx);     R.r[2][2] = 1 - 2 * (xx + yy);
    return R;
}
inline Q4 Q4Slerp(Q4 a, Q4 b, float t) {            // shortest path; nlerp for tiny angles
    float d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (d < 0.0f) { b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; d = -d; }
    float k0, k1;
    if (d > 0.9995f) { k0 = 1.0f - t; k1 = t; }
    else { float th = acosf(d), sn = sinf(th); k0 = sinf((1.0f - t) * th) / sn; k1 = sinf(t * th) / sn; }
    Q4 r = { a.w * k0 + b.w * k1, a.x * k0 + b.x * k1, a.y * k0 + b.y * k1, a.z * k0 + b.z * k1 };
    float n = sqrtf(r.w * r.w + r.x * r.x + r.y * r.y + r.z * r.z); if (n < 1e-9f) return a;
    r.w /= n; r.x /= n; r.y /= n; r.z /= n; return r;
}
inline M3 M3Slerp(const M3& A, const M3& B, float t) { return M3FromQ4(Q4Slerp(Q4FromM3(A), Q4FromM3(B), t)); }


// =============================================================================================================================================
// v15 additions (SDK-free, unit-tested in tools/test_v15.cpp)
// =============================================================================================================================================
// ---- dead bodies: which peds count as ground --------------------------------------------------------------------------------------------
// v14 skipped EVERY ped that still has a vehicle pointer. A ped killed in / thrown out of a car keeps that pointer, so exactly the corpses
// "that come out of a vehicle" were never ground. Returns 0 = accept, else the reason (1 stale matrices, 2 alive and not lying, 3 still seated in its car).
inline int CorpseReject(bool dead, bool hasVehicle, float pelvisOffFromPedXY, float headAbovePelvis, float distToVehicleXY) {
    if (!(pelvisOffFromPedXY < 3.5f)) return 1;                                   // stale / model-space matrices (v14: 2.5; ejected bodies slide further)
    bool lying = fabsf(headAbovePelvis) < 0.35f;
    if (!dead && !lying) return 2;
    if (dead && hasVehicle && !lying && distToVehicleXY < 1.7f) return 3;        // upright and next to its own car: still in the seat, the car's collision is the ground
    return 0;
}

// ---- A / D steering intent ---------------------------------------------------------------------------------------------------------------
namespace steer {
struct Cfg {
    float attack = 0.07f, release = 0.14f;   // s, smoothing of the key axis
    float headDeg = 16.0f, torsoDeg = 9.0f, hipDeg = 6.0f;   // anticipation (look / shoulders / hips lead the turn) at full axis and speed
    float bankDeg = 9.0f;                    // extra lean into the turn at full axis and speed
    float minSpeed = 0.8f, fullSpeed = 4.0f; // m/s: below minSpeed no banking (turn in place owns it), full effect at fullSpeed
    float movingLagDeg = 28.0f;              // moving turns: the model may trail the real heading by this much (at fullSpeed)
};
inline float SpeedFactor(float sp, const Cfg& c) { return Smooth01((sp - c.minSpeed) / (c.fullSpeed - c.minSpeed)); }
// axis: +1 = left, -1 = right. Smoothed with different attack / release times; never overshoots.
inline float SmoothAxis(float cur, float raw, float dt, const Cfg& c) {
    float tau = (fabsf(raw) > fabsf(cur) || raw * cur < 0.0f) ? c.attack : c.release;
    float a = 1.0f - expf(-dt / (tau > 1e-3f ? tau : 1e-3f));
    float r = cur + (raw - cur) * a;
    return r < -1.0f ? -1.0f : (r > 1.0f ? 1.0f : r);
}
struct Out { float roll, hipYaw, torsoYaw, headYaw; };   // degrees; roll + = lean right, yaw + = left (CCW), same conventions as the lean code
inline Out Intent(float axis, float sp, const Cfg& c) {
    float sf = SpeedFactor(sp, c);
    Out o;
    o.roll = -axis * c.bankDeg * sf;
    o.hipYaw = axis * c.hipDeg * (0.4f + 0.6f * sf);
    o.torsoYaw = axis * c.torsoDeg * (0.4f + 0.6f * sf);
    o.headYaw = axis * c.headDeg * (0.6f + 0.4f * sf);    // the head leads even when almost standing
    return o;
}
// how far the model may trail the heading: whole turn-in-place range when slow, movingLagDeg at speed
inline float LagLimit(float sp, float lowSpeedMax, float lowLimitDeg, const Cfg& c) {
    if (sp <= lowSpeedMax) return lowLimitDeg;
    return c.movingLagDeg * SpeedFactor(sp, c);
}
}   // namespace steer

// ---- v15.2: turn-in-place model (the visual yaw lag of the model behind CJ's heading) -------------------------------------------------------
// Why this exists: v15 switched between two sets of rules with HARD thresholds (speed < MaxSpeed: standing turn, speed >= MaxSpeed: "moving turn"
// with the lag clamped to ~2 deg at 1.5 m/s). Holding D while standing, the speed noise of the stepping feet crosses that threshold, the clamp
// then removed up to 30+ degrees of lag in ONE frame and the model snapped. Here everything is continuous:
//   * the speed is low-passed (no flicker around the threshold) and the standing -> moving change is a smooth blend, not a switch,
//   * the lag limit is never applied as a clamp: the lag is pulled towards it at a bounded rate (LimitRate),
//   * every state that switches the effect off (vehicle, mouse aim while moving ...) unwinds at a bounded rate too,
//   * the lag only ever changes the model's yaw rate by a bounded amount on top of the heading's own rate, so a held key gives a constant,
//     gradual rotation (lag settles at turn rate * SmoothTime), like GTA V.
// Sign convention as g_visYaw: lag (deg, CCW +) is what is ADDED to the heading to get the model's yaw; it is fed with -(heading change).
namespace tip {
struct Cfg {
    float smooth       = 0.14f;   // s, unwind time constant when standing
    float movingSmooth = 0.10f;   // s, unwind time constant when moving
    float maxRate      = 540.0f;  // deg/s, hard limit of the unwinding speed
    float maxAngle     = 360.0f;  // deg, largest lag
    float lowSpeed     = 1.5f;    // m/s, standing turn below, moving turn above (blended over 0.8x .. 1.4x of it)
    float speedSmooth  = 0.12f;   // s, low-pass of the speed
    float limitRate    = 160.0f;  // deg/s, how fast an excess over the current lag limit is pulled in (never a clamp)
    float offSmooth    = 0.08f;   // s, unwind time constant while the effect is switched off
    float offRate      = 360.0f;  // deg/s, unwind limit while the effect is switched off
    float aimSmooth    = 0.18f;   // s, unwind time constant while aiming standing still (legs pivot, upper body stays on the aim)
    float aimMaxLag    = 45.0f;   // deg, largest lag while aiming standing still
    int   gradual      = 1;       // 1 = this model, 0 = the v15 hard switch (kept for A/B comparison from the INI)
};
struct State { float lag = 0.0f; float spF = 0.0f; bool init = false; float lim = 360.0f; };
enum Mode { MODE_NORMAL = 0, MODE_OFF = 1, MODE_AIM_IDLE = 2 };

inline float Wrap180(float d) { while (d > 180.0f) d -= 360.0f; while (d < -180.0f) d += 360.0f; return d; }
// 0 = standing, 1 = moving, continuous
inline float MovingBlend(float spF, const Cfg& c) { return Smooth01((spF - c.lowSpeed * 0.8f) / (c.lowSpeed * 0.6f)); }

inline void Accumulate(State& s, const Cfg& c, float dHeadingDeg, float sp, int mode, bool movingAllowed, float dt) {
    dt = Clampf(dt, 0.001f, 0.05f);
    if (!s.init) { s.spF = sp; s.init = true; }
    s.spF += (sp - s.spF) * (1.0f - expf(-dt / (c.speedSmooth > 0.005f ? c.speedSmooth : 0.005f)));
    if (mode == MODE_OFF) return;
    if (!(fabsf(dHeadingDeg) < 90.0f)) return;                          // a teleport / spawn / scripted turn is not followed
    float m = MovingBlend(s.spF, c);
    float acc = movingAllowed ? 1.0f : 1.0f - m;                          // moving turns disabled: fade the effect out with the speed
    if (mode == MODE_AIM_IDLE) acc = 1.0f - m;                            // aiming: only while standing
    s.lag -= dHeadingDeg * acc;
}
inline float Relax(State& s, const Cfg& c, const steer::Cfg& sc, int mode, bool movingAllowed, float dt) {
    dt = Clampf(dt, 0.001f, 0.05f);
    float m = MovingBlend(s.spF, c);
    float tau, rate, lim;
    if (mode == MODE_OFF) { tau = c.offSmooth; rate = c.offRate; lim = c.maxAngle; }
    else if (mode == MODE_AIM_IDLE) { tau = c.aimSmooth; rate = c.maxRate; lim = c.aimMaxLag * (1.0f - m); }
    else if (movingAllowed) {
        tau = c.smooth + (c.movingSmooth - c.smooth) * m; rate = c.maxRate;
        float limMov = sc.movingLagDeg * steer::SpeedFactor(s.spF, sc);
        lim = c.maxAngle + (limMov - c.maxAngle) * m;
    } else {
        tau = c.smooth + (c.offSmooth - c.smooth) * m; rate = c.maxRate + (c.offRate - c.maxRate) * m; lim = c.maxAngle;
    }
    s.lim = lim;
    float a = 1.0f - expf(-dt / (tau > 0.005f ? tau : 0.005f));
    float d = -s.lag * a, md = rate * dt;
    if (d > md) d = md; if (d < -md) d = -md;
    s.lag += d;
    float ex = fabsf(s.lag) - lim;                                         // above the limit: pulled in at a bounded rate, never clamped
    if (ex > 0.0f) { float pull = ex < c.limitRate * dt ? ex : c.limitRate * dt; s.lag += (s.lag > 0.0f ? -pull : pull); }
    s.lag = Clampf(s.lag, -c.maxAngle, c.maxAngle);
    return s.lag;
}
inline float Step(State& s, const Cfg& c, const steer::Cfg& sc, float dHeadingDeg, float sp, int mode, bool movingAllowed, float dt) {
    Accumulate(s, c, dHeadingDeg, sp, mode, movingAllowed, dt);
    return Relax(s, c, sc, mode, movingAllowed, dt);
}
// The v15 rules, verbatim, for the offline comparison test (and Gradual=0 in the INI).
inline float StepLegacy(State& s, const Cfg& c, const steer::Cfg& sc, float dHeadingDeg, float sp, bool off, bool movingAllowed, float dt) {
    dt = Clampf(dt, 0.001f, 0.05f);
    bool movingOk = movingAllowed && sp >= c.lowSpeed;
    if (!off && (sp < c.lowSpeed || movingOk) && fabsf(dHeadingDeg) < 90.0f) s.lag -= dHeadingDeg;
    s.lag = Clampf(s.lag, -c.maxAngle, c.maxAngle);
    bool movingTurn = movingAllowed && sp >= c.lowSpeed && !off;
    if (movingTurn) { float lim = steer::LagLimit(sp, c.lowSpeed, c.maxAngle, sc); s.lag = Clampf(s.lag, -lim, lim); }
    bool off2 = off || (sp > c.lowSpeed * 2.0f && !movingTurn);
    float tau = off2 ? 0.05f : (movingTurn ? c.movingSmooth : c.smooth);
    float a = 1.0f - expf(-dt / tau), d = -s.lag * a, md = c.maxRate * dt;
    if (d > md) d = md; if (d < -md) d = -md;
    s.lag += d;
    return s.lag;
}
}   // namespace tip

// ---- slope lean ----------------------------------------------------------------------------------------------------------------------------
// Ground heights 0.5 m ahead / behind / right / left of the root -> how far the body leans INTO the hill (uphill: forward, downhill: a little back,
// across a slope: towards the uphill side). Signs: pitch + = forward, roll + = right (as Posture).
struct SlopeLean { float pitchDeg, rollDeg; };
inline SlopeLean SlopeLeanFrom(float zAhead, float zBehind, float zRight, float zLeft, float spacing, float upShare, float downShare, float rollShare, float maxDeg, float sp) {
    SlopeLean o = { 0.0f, 0.0f };
    if (!(Finite(zAhead + zBehind + zRight + zLeft)) || spacing < 0.05f) return o;
    float gf = (zAhead - zBehind) / (2.0f * spacing), gr = (zRight - zLeft) / (2.0f * spacing);
    float af = atanf(gf) * 57.29578f, ar = atanf(gr) * 57.29578f;
    if (fabsf(af) > 62.0f) af = af > 0 ? 62.0f : -62.0f;                         // a cliff face / wall edge is not a slope CJ walks on
    if (fabsf(ar) > 62.0f) ar = ar > 0 ? 62.0f : -62.0f;
    float ramp = Smooth01((sp - 0.25f) / 1.2f);                                    // standing still: no lean
    o.pitchDeg = Clampf(af * (af > 0 ? upShare : downShare), -maxDeg, maxDeg) * ramp;
    o.rollDeg  = Clampf(ar * rollShare, -maxDeg, maxDeg) * ramp;
    return o;
}

}   // namespace mmleg
