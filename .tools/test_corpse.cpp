// Offline test for the v15.3.2 corpse model.  g++ -std=c++17 -O1 tools/test_corpse.cpp -I. -o t && ./t
#include "../mm_legmatch.h"
#include <cstdio>
#include <cstdlib>
using namespace mmleg;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
static float fr() { return (float)rand() / RAND_MAX * 2.0f - 1.0f; }

// brute force: is p inside the capsule (union of elliptic cylinder 0<=s<=L and end ellipsoids)?
static bool Inside(const Capsule& k, Vec p) {
    Vec ab = k.b - k.a; float L = Len(ab); Vec u = ab * (1.0f / L);
    for (int e = 0; e < 2; ++e) { Vec d = p - (e ? k.b : k.a); float q1 = Dot(d, k.e1) / k.ra, q2 = Dot(d, k.e2) / k.rb, q3 = Dot(d, u) / k.rc; if (q1 * q1 + q2 * q2 + q3 * q3 <= 1.0f) return true; }
    Vec d = p - k.a; float s = Dot(d, u); if (s < 0 || s > L) return false;
    float q1 = Dot(d, k.e1) / k.ra, q2 = Dot(d, k.e2) / k.rb; return q1 * q1 + q2 * q2 <= 1.0f;
}
static bool gz0(void*, float, float, float, float* z) { *z = 0.0f; return true; }

int main() {
    srand(3);
    // 1. exactness: Top() equals brute-force ray marching, circular and elliptic, random orientations
    int checked = 0;
    for (int t = 0; t < 4000; ++t) {
        CorpseField f;
        Vec a = V(fr(), fr(), 0.3f + 0.2f * fr()), b = V(a.x + fr() * 0.6f, a.y + fr() * 0.6f, a.z + fr() * 0.6f);
        if (t & 1) f.Add(a, b, 0.05f + 0.1f * fabsf(fr())); else f.AddEll(a, b, V(fr(), fr(), fr()), 0.08f + 0.12f * fabsf(fr()), 0.05f + 0.06f * fabsf(fr()));
        if (f.n == 0) continue;
        float x = a.x + fr() * 0.3f, y = a.y + fr() * 0.3f, z, nx, ny, nz;
        bool hit = f.Top(x, y, 3.0f, -3.0f, &z, &nx, &ny, &nz);
        float zm = -1e9f; bool bh = false;
        for (float zz = 3.0f; zz > -3.0f; zz -= 0.0005f) if (Inside(f.c[0], V(x, y, zz))) { zm = zz; bh = true; break; }
        CHECK(hit == bh, "hit mismatch %d %d (t=%d)", hit, bh, t);
        if (hit && bh) { ++checked; CHECK(fabsf(z - zm) < 0.002f, "top z %f vs brute force %f (t=%d)", z, zm, t);
                         CHECK(fabsf(Len(V(nx, ny, nz)) - 1.0f) < 1e-3f && nz >= -1e-4f, "normal"); }
    }
    printf("exactness: %d surface points compared with brute force\n", checked);
    CHECK(checked > 100, "too few hits");

    // 2. a lying torso: height depends on how it lies
    {   // body axis along +Y, ground z = 0
        CorpseCfg c; c.anchor = 0; c.bodyScale = 1.0f;     // geometry check at scale 1 (v15.3.3 default is 0.85)
        BoneSet back, side;
        auto setup = [&](BoneSet& B, bool onBack) {
            const float zc = onBack ? 0.115f : 0.19f;                     // bone line height = vertical half thickness
            for (int i = 0; i < 64; ++i) B.have[i] = false;
            B.have[1] = B.have[3] = B.have[4] = B.have[41] = B.have[51] = true;
            B.p[1] = V(0, 0.0f, zc); B.p[3] = V(0, 0.2f, zc); B.p[4] = V(0, 0.5f, zc);
            if (onBack) { B.p[41] = V(-0.1f, 0, zc); B.p[51] = V(0.1f, 0, zc); }     // hips across X: lateral axis horizontal
            else        { B.p[41] = V(0, 0, zc + 0.1f); B.p[51] = V(0, 0, zc - 0.1f); } // on its side: lateral axis vertical
        };
        setup(back, true); setup(side, false);
        CorpseField fb, fs;
        BuildCorpse(fb, back, c, nullptr, nullptr); BuildCorpse(fs, side, c, nullptr, nullptr);
        float zb, zs, nx, ny, nz;
        CHECK(fb.Top(0, 0.45f, 2, -1, &zb, &nx, &ny, &nz), "back top"); CHECK(fs.Top(0, 0.45f, 2, -1, &zs, &nx, &ny, &nz), "side top");
        printf("chest top lying on back %.3f m, on side %.3f m (round model would say %.3f both)\n", zb, zs, 0.115f + 0.15f * 1.15f);
        CHECK(fabsf(zb - (0.115f + c.chestHD)) < 0.02f, "back height %f", zb);
        CHECK(fabsf(zs - (0.19f + c.chestHW)) < 0.03f, "side height %f", zs);
        CHECK(zs > zb + 0.1f, "side must be higher than back");
        {   // v15.3.3: the thickness scale lowers the surface by (1 - scale) of the half depth
            CorpseCfg c2 = c; c2.bodyScale = 0.85f;
            CorpseField f2; BuildCorpse(f2, back, c2, nullptr, nullptr);
            float z2; CHECK(f2.Top(0, 0.45f, 2, -1, &z2, &nx, &ny, &nz), "scaled top");
            printf("scaled body (x0.85): lying on back %.3f m\n", z2);
            CHECK(fabsf(z2 - (0.115f + c.chestHD * 0.85f)) < 0.02f, "scaled back height %f", z2);
            CHECK(z2 < zb - 0.01f, "scaled body must be lower");
        }
    }
    // 3. anchoring: a piece resting on the ground touches it, a raised piece is left alone
    {
        CorpseCfg c; BoneSet B; B.have[41] = B.have[42] = B.have[43] = true;
        B.p[41] = V(0, 0, 0.10f); B.p[42] = V(0.4f, 0, 0.12f); B.p[43] = V(0.8f, 0, 0.80f);       // thigh rests (its bone line 0.10..0.12 above floor), calf raised
        CorpseField f; int an = BuildCorpse(f, B, c, gz0, nullptr);
        float lowest = 1e9f; for (int i = 0; i < 3; ++i) lowest = fminf(lowest, f.Bottom(i));
        printf("anchored %d pieces, lowest thigh bottom %.4f\n", an, lowest);
        CHECK(an >= 3, "thigh pieces anchored (%d)", an);
        CHECK(fabsf(lowest) < 0.004f, "resting pieces must touch the floor: %f", lowest);
        CHECK(f.Bottom(f.n - 1) > 0.3f, "raised calf piece must stay raised (%f)", f.Bottom(f.n - 1));
    }
    // 4. footprint: never lower than the centre sample, and catches a ridge next to the point
    {
        CorpseField f; f.Add(V(0.03f, -1, 0.1f), V(0.03f, 1, 0.1f), 0.05f);   // a thin arm along Y, 3 cm beside x = 0
        float z1, z2, a, b, c;
        bool h1 = f.Top(0.0f, 0, 2, -1, &z1, &a, &b, &c), h2 = f.TopFoot(0.0f, 0, 0.04f, 2, -1, &z2, &a, &b, &c);
        CHECK(h1 && h2 && z2 >= z1 - 1e-6f, "footprint lower than centre");
        float z3, z4; f.Top(0.09f, 0, 2, -1, &z3, &a, &b, &c); bool h5 = f.TopFoot(0.09f, 0, 0.04f, 2, -1, &z4, &a, &b, &c);
        CHECK(h5 && z4 > 0.14f, "footprint should reach the ridge beside the point (%f)", z4);
    }
    printf(fails ? "\n%d FAILURES\n" : "\nall corpse tests passed\n", fails);
    return fails ? 1 : 0;
}
