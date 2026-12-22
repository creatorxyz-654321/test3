// =============================================================================
//  mm_database.h  --  Stage 4 motion-matching database + query (no game/SDK deps)  [v11: + turn-clip query]
//
//  File format "MMDB" v1 (little endian), written by tools/ifp_to_mmdb.py:
//    header  32 bytes: char magic[4]="MMDB"; u32 version=1; u32 numClips; u32 numFrames;
//                      u32 featDim; f32 sampleRate; u32 reserved[2]
//    f32 mean[featDim]; f32 stdev[featDim]; f32 weight[featDim]
//    clip table, numClips x 48 bytes:
//                      char name[32]; u32 firstFrame; u32 frameCount; f32 duration; u32 looping
//    f32 features[numFrames * featDim]   (RAW values; normalised here)
//
//  Feature vector (FEAT_DIM = 9), all in the character's local frame (x = right, y = forward):
//    0,1  root velocity (m/s)
//    2,3  root displacement at +0.2 s (m)
//    4,5  root displacement at +0.4 s (m)
//    6,7  root displacement at +0.6 s (m)
//    8    heading change at +0.4 s (rad, counter-clockwise positive)
// =============================================================================
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <vector>

namespace mmdb {

static const int FEAT_DIM = 9;

struct ClipInfo {
    char     name[32];
    uint32_t firstFrame;
    uint32_t frameCount;
    float    duration;
    uint32_t looping;
};

// v11: a clip that turns the character in place (non-looping, large net yaw, almost no travel).
// 'yaw' is the TOTAL root heading change of the clip in radians (CCW positive), recovered from
// feature 8 (yaw change over the next 0.4 s) by chaining it along the clip.
struct TurnCand {
    int   clip;
    float yaw;
    float duration;
};

struct Match {
    int   clip;     // index into clips
    int   frame;    // frame inside the clip
    float time;     // seconds inside the clip
    float cost;     // normalised squared distance (+ switch penalty)
};

// Builds a query from the character's current motion. vr/vf = velocity in local frame (m/s),
// omega = turn rate (rad/s, CCW positive). Constant-speed, constant-turn-rate extrapolation.
inline void BuildTrajectoryQuery(float vr, float vf, float omega, float* out /*FEAT_DIM*/) {
    out[0] = vr; out[1] = vf;
    float px = 0.0f, py = 0.0f, ang = 0.0f;   // position in the *current* local frame
    const float step = 0.05f;
    float t = 0.0f;
    int slot = 0;
    const float marks[3] = { 0.2f, 0.4f, 0.6f };
    float yawAt04 = omega * 0.4f;
    while (slot < 3) {
        // velocity vector rotated by accumulated heading change (CCW rotation of the frame
        // means the world velocity appears rotated clockwise in the original frame -> use +ang
        // for the body-fixed velocity direction)
        float c = cosf(ang), s = sinf(ang);
        float wx = vr * c - vf * s;
        float wy = vr * s + vf * c;
        px += wx * step; py += wy * step;
        ang += omega * step;
        t += step;
        if (t + 1e-4f >= marks[slot]) {
            out[2 + slot * 2]     = px;
            out[2 + slot * 2 + 1] = py;
            ++slot;
        }
    }
    out[8] = yawAt04;
}

class Database {
public:
    std::vector<ClipInfo> clips;
    std::vector<float>    feats;          // normalised, weighted: (raw-mean)/std*sqrt(w)
    float mean[FEAT_DIM], inv[FEAT_DIM];  // inv = sqrt(w)/std
    int   featDim = 0;
    float sampleRate = 30.0f;
    uint32_t numFrames = 0;
    bool  loaded = false;
    std::vector<TurnCand> turns;          // v11: turn-in-place candidates found in the database

    // v11: scans the RAW features of one clip (call before normalisation).
    static bool ClipTurnStats(const float* raw, uint32_t n, float rate, float& totalYaw, float& meanSpeed) {
        if (n < 4) return false;
        int step = (int)(0.4f * rate + 0.5f);
        if (step < 1) step = 1;
        uint32_t idx = 0; totalYaw = 0.0f;
        for (;;) {
            totalYaw += raw[(size_t)idx * FEAT_DIM + 8];
            if (idx + (uint32_t)step >= n - 1) break;
            idx += (uint32_t)step;
        }
        double sp = 0.0;
        for (uint32_t i = 0; i < n; ++i) {
            float vx = raw[(size_t)i * FEAT_DIM], vy = raw[(size_t)i * FEAT_DIM + 1];
            sp += sqrt((double)vx * vx + (double)vy * vy);
        }
        meanSpeed = (float)(sp / n);
        return true;
    }

    // v11: picks the turn clip that best matches the heading change still needed (radians, CCW +).
    //  * forward   : clip yaw has the same sign as 'needed' (the clip itself rotates the character that way)
    //  * reversed  : only if allowReverse; the clip is played backwards and so turns the opposite way
    //  A clip is rejected if it would overshoot the needed angle by more than tolRad, so a 180 deg clip is
    //  never used for a 100 deg turn. Returns false when nothing suitable exists (caller turns procedurally).
    bool QueryTurn(float needed, bool allowReverse, float tolRad, int& clipOut, bool& reversedOut, float& yawOut) const {
        float best = 3.4e38f; int bc = -1; bool br = false; float by = 0.0f;
        for (size_t i = 0; i < turns.size(); ++i) {
            const TurnCand& t = turns[i];
            for (int rev = 0; rev < (allowReverse ? 2 : 1); ++rev) {
                float eff = rev ? -t.yaw : t.yaw;                  // rotation the playback actually produces
                if ((eff > 0.0f) != (needed > 0.0f)) continue;
                if (fabsf(eff) > fabsf(needed) + tolRad) continue;  // would overshoot
                float cost = fabsf(needed - eff) + (rev ? 0.35f : 0.0f);
                if (cost < best) { best = cost; bc = (int)t.clip; br = rev != 0; by = eff; }
            }
        }
        if (bc < 0) return false;
        clipOut = bc; reversedOut = br; yawOut = by;
        return true;
    }

    // Returns true on success; on failure 'err' (if given) gets a short reason.
    bool Load(const char* path, const char** err = nullptr) {
        loaded = false;
        FILE* f = fopen(path, "rb");
        if (!f) { if (err) *err = "file not found"; return false; }
        char magic[4]; uint32_t ver = 0, nc = 0, nf = 0, fd = 0, res[2]; float sr = 0;
        bool ok = fread(magic, 1, 4, f) == 4 && fread(&ver, 4, 1, f) == 1 && fread(&nc, 4, 1, f) == 1 &&
                  fread(&nf, 4, 1, f) == 1 && fread(&fd, 4, 1, f) == 1 && fread(&sr, 4, 1, f) == 1 &&
                  fread(res, 4, 2, f) == 2;
        if (!ok || memcmp(magic, "MMDB", 4) != 0) { fclose(f); if (err) *err = "bad header"; return false; }
        if (ver != 1 || fd != (uint32_t)FEAT_DIM || nc == 0 || nc > 4096 || nf == 0 || nf > 4000000u) {
            fclose(f); if (err) *err = "unsupported version / sizes"; return false;
        }
        float m[FEAT_DIM], sd[FEAT_DIM], w[FEAT_DIM];
        ok = fread(m, 4, FEAT_DIM, f) == (size_t)FEAT_DIM && fread(sd, 4, FEAT_DIM, f) == (size_t)FEAT_DIM &&
             fread(w, 4, FEAT_DIM, f) == (size_t)FEAT_DIM;
        std::vector<ClipInfo> c(nc);
        if (ok) ok = fread(c.data(), sizeof(ClipInfo), nc, f) == nc;
        std::vector<float> raw((size_t)nf * FEAT_DIM);
        if (ok) ok = fread(raw.data(), 4, raw.size(), f) == raw.size();
        fclose(f);
        if (!ok) { if (err) *err = "truncated file"; return false; }
        for (uint32_t i = 0; i < nc; ++i) {
            c[i].name[31] = 0;
            if ((uint64_t)c[i].firstFrame + c[i].frameCount > nf || c[i].frameCount == 0) {
                if (err) *err = "clip table out of range";
                return false;
            }
        }
        std::vector<TurnCand> tc;
        for (uint32_t i = 0; i < nc; ++i) {
            if (c[i].looping) continue;
            float ty = 0.0f, ms = 0.0f;
            if (!ClipTurnStats(&raw[(size_t)c[i].firstFrame * FEAT_DIM], c[i].frameCount, sr > 1.0f ? sr : 30.0f, ty, ms)) continue;
            if (fabsf(ty) < 0.436f || ms > 1.6f) continue;       // >= 25 deg and little travel (stepping turns drift ~1 m/s)
            TurnCand t; t.clip = (int)i; t.yaw = ty; t.duration = c[i].duration; tc.push_back(t);
        }
        for (int k = 0; k < FEAT_DIM; ++k) {
            mean[k] = m[k];
            float s = sd[k] > 1e-4f ? sd[k] : 1e-4f;
            inv[k] = sqrtf(w[k] > 0.0f ? w[k] : 0.0f) / s;
        }
        for (uint32_t i = 0; i < nf; ++i)
            for (int k = 0; k < FEAT_DIM; ++k)
                raw[(size_t)i * FEAT_DIM + k] = (raw[(size_t)i * FEAT_DIM + k] - mean[k]) * inv[k];
        clips.swap(c);
        turns.swap(tc);
        feats.swap(raw);
        featDim = FEAT_DIM; sampleRate = sr > 1.0f ? sr : 30.0f; numFrames = nf;
        loaded = true;
        return true;
    }

    // Brute-force nearest neighbour. A match that is not a natural continuation of
    // (curClip, curFrame) pays 'switchPenalty', which keeps playback from jittering between
    // near-equal candidates. curClip < 0 = nothing playing.
    bool Query(const float* rawQuery, int curClip, int curFrame, float switchPenalty, Match& out) const {
        if (!loaded) return false;
        float q[FEAT_DIM];
        for (int k = 0; k < FEAT_DIM; ++k) q[k] = (rawQuery[k] - mean[k]) * inv[k];
        float best = 3.4e38f; int bc = -1, bf = 0;
        for (size_t ci = 0; ci < clips.size(); ++ci) {
            const ClipInfo& c = clips[ci];
            for (uint32_t fi = 0; fi < c.frameCount; ++fi) {
                const float* f = &feats[(size_t)(c.firstFrame + fi) * FEAT_DIM];
                float d = 0.0f;
                for (int k = 0; k < FEAT_DIM; ++k) { float e = q[k] - f[k]; d += e * e; }
                bool continuing = ((int)ci == curClip) && (curFrame >= 0) &&
                                  ((int)fi >= curFrame - 1) && ((int)fi <= curFrame + 6);
                if (!continuing) d += switchPenalty;
                if (d < best) { best = d; bc = (int)ci; bf = (int)fi; }
            }
        }
        if (bc < 0) return false;
        out.clip = bc; out.frame = bf; out.cost = best;
        out.time = (float)bf / sampleRate;
        return true;
    }
};

} // namespace mmdb
