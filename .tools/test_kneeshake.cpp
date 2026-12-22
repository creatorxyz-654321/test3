// tools/test_kneeshake.cpp -- v15.4: a bent (crouched) leg must not move sideways when the foot IK makes small corrections.
//   g++ -std=c++17 -O1 -I.. test_kneeshake.cpp -o test_kneeshake && ./test_kneeshake      (against v15.3.x: -I<old dir>, it fails)
// The rig is bent with the knee forward (+y), the learned hinge is deliberately off by a few degrees (as after learning it from another pose).
#include "../mm_footik.h"
#include <stdio.h>
using namespace mmik;

static const int PARENT[5] = { -1, 0, 1, 2, 3 };
static void Put(float* m, Vec x, Vec y, Vec z, Vec p) {
    float v[16] = { x.x, x.y, x.z, 0, y.x, y.y, y.z, 0, z.x, z.y, z.z, 0, p.x, p.y, p.z, 1 };
    for (int i = 0; i < 16; ++i) m[i] = v[i];
}
int main() {
    Rig r; r.num = 5; r.parent = PARENT; r.pelvis = 0; r.hip[0] = r.hip[1] = 1; r.knee[0] = r.knee[1] = 2; r.ankle[0] = r.ankle[1] = 3; r.toe[0] = r.toe[1] = 4;
    int fail = 0; float worstSide = 0.0f, worstNoop = 0.0f, worstReach = 0.0f;
    for (int crouch = 0; crouch <= 10; ++crouch) {
        const float hz = 0.95f - 0.05f * crouch;                                   // hip height: from nearly straight to deeply bent
        const Vec H = V(0, 0, hz), A = V(0, 0, 0.085f);
        const float l1 = 0.45f, l2 = 0.48f, d = Len(A - H), a = (l1 * l1 - l2 * l2 + d * d) / (2 * d), h = sqrtf(fmaxf(0.0f, l1 * l1 - a * a));
        const Vec K = V(0, h, hz - a);
        float m0[16 * 5];
        const Vec X = V(1, 0, 0), Y = V(0, 1, 0), Z = V(0, 0, 1);
        Put(m0, X, Y, Z, H + V(0, 0, 0.05f)); Put(m0 + 16, X, Y, Z, H); Put(m0 + 32, X, Y, Z, K); Put(m0 + 48, X, Y, Z, A); Put(m0 + 64, X, Y, Z, A + V(0, 0.15f, -0.05f));
        const Vec trueHinge = Norm(Cross(A - K, K - H));
        for (int deg = -15; deg <= 15; deg += 5) {
            const Vec hinge = QRotate(QFromAxisAngle(Norm(K - H), deg * 0.01745329f), trueHinge);
            const Vec hinge2 = QRotate(QFromAxisAngle(Y, deg * 0.01745329f), hinge);
            float m[16 * 5];
            memcpy(m, m0, sizeof m); SolveLegTwoBone(m, r, 0, A, hinge2, 1.0f, 1.0f);
            const float noop = Len(PosOf(m, 2) - K); if (noop > worstNoop) worstNoop = noop;
            for (int s = -3; s <= 3; ++s) {                                        // vertical corrections of a few mm .. cm
                const Vec T = A + V(0, 0, 0.005f * s);
                memcpy(m, m0, sizeof m); SolveLegTwoBone(m, r, 0, T, hinge2, 1.0f, 1.0f);
                const float side = fabsf(PosOf(m, 2).x - K.x); if (side > worstSide) worstSide = side;
                if (Len(T - H) < (l1 + l2) * 0.999f) { const float e = Len(PosOf(m, 3) - T); if (e > worstReach) worstReach = e; }
            }
        }
    }
    printf("knee sideways max %.4f m | moved on an unchanged target %.4f m | ankle miss max %.4f m\n", worstSide, worstNoop, worstReach);
    if (worstSide > 0.002f) ++fail;
    if (worstNoop > 0.0005f) ++fail;
    if (worstReach > 0.002f) ++fail;
    printf(fail ? "FAILED (%d)\n" : "ALL PASSED\n", fail);
    return fail ? 1 : 0;
}
