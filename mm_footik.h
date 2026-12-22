// =============================================================================
// mm_footik.h  --  MotionMatching v15.3: FOOT IK, a native port of ozz-animation's foot_ik sample
// =============================================================================
// Source studied: ozz-animation  samples/foot_ik/sample_foot_ik.cc, src/animation/runtime/ik_two_bone_job.cc, ik_aim_job.cc.
// No game / SDK dependencies (tools/test_footik.cpp exercises everything offline against synthetic legs, stairs and slopes).
//
// What is ported (same algorithm, same order as the sample's OnUpdate):
//   1. character height     : GTA owns the ped's root height (physics), so the sample's "UpdateCharacterHeight" becomes the ground under the root
//   2. RaycastLegs          : one ray per leg, starting kFootRayHeightOffset (0.5 m) above the animated ankle, going straight down
//   3. UpdateAnklesTarget   : Thales construction. The ankle target C is the point whose sole (footHeight along the hit NORMAL) touches the
//                             floor, not simply "hit + footHeight" (wrong on slopes)
//   4. UpdatePelvisOffset   : the skeleton is moved down by the largest ankle-to-target displacement, so the lowest foot touches the ground
//                             without any IK and only the OTHER leg is bent
//   5. UpdateFootIK         : IKTwoBoneJob on hip / knee / ankle (law of cosines, soften, pole vector keeps the bend plane, weight),
//                             then IKAimJob on the ankle (ankle up axis -> floor normal, pole keeps the foot's heading)
// The two jobs are ported line by line (SoftenTarget, ComputeMidJoint, ComputeStartJoint, WeightOutput; ComputeOffsettedForward is not
// needed because the sample never sets an aim offset). ozz works on SoA local transforms; GTA hands us world-space bone matrices at render
// time, so a correction quaternion (expressed in the joint's own frame, exactly as in ozz: local = local * correction) is applied as the
// equivalent rigid world rotation of the joint's subtree about the joint position.
//
// What had to be ADDED because the sample is an idle pose standing on a mesh, and GTA animates walking / running / crouching:
//   * planted weight   : a swinging foot must not be nailed to the ground. The weight comes from the animated clearance above the plane the
//                        animation assumed (flat, through the root's ground), exactly the quantity the old controller used.
//   * terrain delta    : the target is A + (C - Cflat), i.e. the ozz target relative to the target on flat ground, so flat ground never changes
//                        the animation at all and a planted foot lands exactly on the ozz target C.
//   * rig constants    : the sample hard-codes kKneeAxis (z), kAnkleForward (-x), kAnkleUp (y) for its Mixamo skeleton. CJ's bone frames are
//                        learned from the animated pose (knee hinge = normal of the hip-knee-ankle plane, ankle up = floor normal at idle).
//   * smoothing        : weights, targets, normals and the pelvis offset are low-passed (the sample has no temporal state).
//   * v15.3.6 FLAT GROUND = HANDS OFF: the planted-foot pull and the hard floor compared the ANIMATED sole with the CALIBRATED foot / toe height, so on flat
//                        ground they corrected nothing but the difference between the pose and the calibration (a crouch / jump charge, feet pressed into the
//                        floor, a 1 cm calibration error, a trembling pose): both ankles were lifted (\"standing on an invisible object\") or followed the animation's
//                        noise (shake), and the pelvis moved with them. TerrainW() tells flat ground (surface within a few mm of the plane the animation assumed,
//                        not tilted) from real terrain / objects; on flat ground the pull is off and the hard floor has FlatSlack of tolerance, so the animation is
//                        left exactly as it is; real surfaces (steps, bodies, boxes, slopes) get the full v15.3.5 treatment. The foot / toe heights and the
//                        ankle frame are now learned from an UPRIGHT stance only and an odd pose cannot throw a learned ankle frame away. [FootIK] FlatFix=0 = old.
//   * v15.3.5 SIZE PROFILE (oversized skins, Hulk): every length above (ray 0.5 m, plant window 5..22 cm, step 0.38 m, pelvis drop 0.36 m, foot height
//                        range 3..20 cm, ...) is tuned for CJ's 0.94 m leg. On a skeleton 2x CJ the foot height was never measured (out of range), the
//                        ankle frame was never learned (its flat-pose test used the wrong default height), a step of a Hulk's size counted as a wall and the
//                        pelvis could not drop far enough. FootIK::UpdateSize() measures the animated leg length; ONLY when it is >= bigMinScale x CJ's
//                        (default 1.25) every length is scaled by that factor (FootIK::eff / FootIK::S). Below it S is exactly 1.0f, eff is a verbatim
//                        copy of cfg and no code path differs from v15.3.4: CJ and every normal ped are bit-for-bit unchanged (tools/test_footik_regress.cpp).
// =============================================================================
#pragma once
#include "mm_legmatch.h"

namespace mmik {
using namespace mmleg;

typedef bool (*GroundFn)(void* ctx, float x, float y, float zTop, float zBottom,
                         float* outZ, float* outNx, float* outNy, float* outNz);   // nz<=0 -> no normal available

// =============================================================================================================================================
// quaternion helpers (Q4 = w,x,y,z; Hamilton product; v' = q v q^-1)
// =============================================================================================================================================
inline Q4 QId() { Q4 q; q.w = 1.0f; q.x = q.y = q.z = 0.0f; return q; }
inline Q4 QMul(Q4 a, Q4 b) {   // a * b : b is applied first
    Q4 r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}
inline Q4 QNormalize(Q4 q) {
    float n = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!(n > 1e-9f)) return QId();
    float k = 1.0f / n; q.w *= k; q.x *= k; q.y *= k; q.z *= k; return q;
}
inline Q4 QFixW(Q4 q) { if (q.w < 0.0f) { q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z; } return q; }   // ozz: w >= 0 so NLerp takes the short way
inline Vec QRotate(Q4 q, Vec v) { Vec u = V(q.x, q.y, q.z); Vec t = Cross(u, v) * 2.0f; return v + t * q.w + Cross(u, t); }
inline Q4 QFromAxisAngle(Vec axis, float ang) { float s = sinf(ang * 0.5f); Q4 q; q.w = cosf(ang * 0.5f); q.x = axis.x * s; q.y = axis.y * s; q.z = axis.z * s; return q; }
// ozz SimdQuaternion::FromAxisCosAngle: rotation of acos(c) (0..pi) about a unit axis, from the cosine only (no acos / sin / cos)
inline Q4 QFromAxisCos(Vec axis, float c) {
    c = Clampf(c, -1.0f, 1.0f);
    float hc2 = (c + 1.0f) * 0.5f;
    float ch = sqrtf(hc2), sh = sqrtf(fmaxf(0.0f, 1.0f - hc2));
    Q4 q; q.w = ch; q.x = axis.x * sh; q.y = axis.y * sh; q.z = axis.z * sh; return q;
}
// ozz SimdQuaternion::FromVectors (inputs need not be unit): shortest arc taking `from` onto `to`
inline Q4 QFromVectors(Vec from, Vec to) {
    float nn = sqrtf(Dot(from, from) * Dot(to, to));
    if (nn < 1e-6f) return QId();
    float real = nn + Dot(from, to);
    Q4 q;
    if (real < 1e-6f * nn) {   // opposite: 180 degrees about an arbitrary orthogonal axis
        if (fabsf(from.x) > fabsf(from.z)) { q.x = -from.y; q.y = from.x; q.z = 0.0f; }
        else                               { q.x = 0.0f; q.y = -from.z; q.z = from.y; }
        q.w = 0.0f;
    } else {
        Vec c = Cross(from, to);
        q.w = real; q.x = c.x; q.y = c.y; q.z = c.z;
    }
    return QNormalize(q);
}
// ozz WeightOutput: NLerp from identity (the quaternion is first made w >= 0 so the shortest path is taken)
inline Q4 QWeight(Q4 q, float weight) {
    q = QFixW(q);
    if (weight >= 1.0f) return q;
    float w = weight > 0.0f ? weight : 0.0f;
    Q4 r; r.w = 1.0f + (q.w - 1.0f) * w; r.x = q.x * w; r.y = q.y * w; r.z = q.z * w;
    return QNormalize(r);
}

// =============================================================================================================================================
// joint frames. A Joint is an orthonormal right-handed frame (columns = bone axes) + position, in WORLD space. ozz's "model space" matrices
// are the same thing with the root as origin.
// =============================================================================================================================================
struct Joint { M3 R; Vec p; bool ok; };
inline Joint JointFromBone(const float* m) {
    Joint j; j.R = M3FromBone(m); float fl = 1.0f; j.ok = M3Ortho(j.R, &fl); j.p = V(m[12], m[13], m[14]); return j;
}
inline Vec ToLocalVec(const Joint& j, Vec w)   { return M3Apply(M3T(j.R), w); }
inline Vec ToLocalPoint(const Joint& j, Vec w) { return M3Apply(M3T(j.R), w - j.p); }
inline Vec ToWorldVec(const Joint& j, Vec l)   { return M3Apply(j.R, l); }

// =============================================================================================================================================
// IKTwoBoneJob  (ozz src/animation/runtime/ik_two_bone_job.cc)
//   start = hip (thigh), mid = knee (calf), end = ankle. midAxis = the knee's hinge axis in the KNEE's local frame (unit; its sign must be the
//   one for which the knee bends the normal way: cross(start_mid, midAxis) . mid_end > 0, i.e. midAxis = normalize(cross(calf, thigh)) = cross(A-K, K-H)).
//   pole is a WORLD vector: the bend plane is rotated so the knee points towards it. Output corrections are in each joint's own frame.
// =============================================================================================================================================
struct TwoBoneIn  { Joint start, mid, end; Vec target, pole, midAxis; float soften, weight, twist; };
struct TwoBoneOut { Q4 start, mid; bool reached; };

inline bool TwoBone(const TwoBoneIn& j, TwoBoneOut* o) {
    o->start = QId(); o->mid = QId(); o->reached = false;
    if (!j.start.ok || !j.mid.ok || !j.end.ok) return false;
    if (fabsf(Len(j.midAxis) - 1.0f) > 0.02f) return false;                // ozz Validate(): mid_axis must be normalized
    if (j.weight <= 0.0f) return true;                                      // ozz: weight 0 = no correction, target not reached

    // IKConstantSetup ----------------------------------------------------------------------------------------------------------------------
    const Vec start_ms = ToLocalPoint(j.mid, j.start.p), end_ms = ToLocalPoint(j.mid, j.end.p);
    const Vec mid_ss = ToLocalPoint(j.start, j.mid.p),   end_ss = ToLocalPoint(j.start, j.end.p);
    const Vec start_mid_ms = start_ms * -1.0f;
    const Vec mid_end_ms = end_ms;
    const Vec start_mid_ss = mid_ss;
    const Vec mid_end_ss = end_ss - mid_ss;
    const Vec start_end_ss = end_ss;
    const float smL2 = Dot(start_mid_ss, start_mid_ss), meL2 = Dot(mid_end_ss, mid_end_ss), seL2 = Dot(start_end_ss, start_end_ss);
    if (!(smL2 > 1e-8f) || !(meL2 > 1e-8f)) return false;

    // SoftenTarget -------------------------------------------------------------------------------------------------------------------------
    const Vec t_orig_ss = ToLocalPoint(j.start, j.target);
    const float tl2_orig = Dot(t_orig_ss, t_orig_ss);
    const float smL = sqrtf(smL2), meL = sqrtf(meL2), tlo = sqrtf(tl2_orig);
    const float diffAbs = fabsf(smL - meL), chain = smL + meL;
    const float da = chain * Clampf(j.soften, 0.0f, 1.0f);
    const float ds = chain - da;
    const bool cx = tlo > da, cy = tlo > 0.0f, cz = tlo > diffAbs, cw = ds > 0.0f;
    Vec t_ss; float tl2;
    if (cx && cy && cw) {
        const float alpha = (tlo - da) / ds;
        const float op = alpha + 3.0f, op2 = op * op, op4 = op2 * op2;      // 1 - 3^4 / (alpha + 3)^4 approximates an exponential, derivative 1 at 0
        const float ratio = 81.0f / op4;
        const float len = da + ds - ds * ratio;
        tl2 = len * len;
        t_ss = t_orig_ss * (len / tlo);
    } else { t_ss = t_orig_ss; tl2 = tl2_orig; }
    o->reached = (!cx && cz) && j.weight >= 1.0f;

    // ComputeMidJoint ----------------------------------------------------------------------------------------------------------------------
    const float sum = smL2 + meL2;
    const float half_rlen = 0.5f / sqrtf(smL2 * meL2);
    const float cosCorr = Clampf((sum - tl2) * half_rlen, -1.0f, 1.0f);         // law of cosines, corrected triangle
    const float cosInit = Clampf((sum - seL2) * half_rlen, -1.0f, 1.0f);        // ... and the animated one
    const float corrAngle = acosf(cosCorr);
    float initAngle = acosf(cosInit);
    if (Dot(Cross(start_mid_ms, j.midAxis), mid_end_ms) < 0.0f) initAngle = -initAngle;   // bent backwards: negative angle
    const Q4 midRot = QFromAxisAngle(j.midAxis, corrAngle - initAngle);

    // ComputeStartJoint --------------------------------------------------------------------------------------------------------------------
    const Vec pole_ss = ToLocalVec(j.start, j.pole);
    const Vec mid_end_ss_final = ToLocalVec(j.start, ToWorldVec(j.mid, QRotate(midRot, mid_end_ms)));
    const Vec start_end_ss_final = start_mid_ss + mid_end_ss_final;
    const Q4 end_to_target = QFromVectors(start_end_ss_final, t_ss);
    Q4 startRot = end_to_target;
    if (tl2 > 0.0f) {
        const Vec ref_n = Cross(t_ss, pole_ss);
        const Vec mid_axis_ss = ToLocalVec(j.start, ToWorldVec(j.mid, j.midAxis));
        const Vec joint_n = QRotate(end_to_target, mid_axis_ss);                 // chain plane normal = the knee hinge, carried along by the arc
        const float rn2 = Dot(ref_n, ref_n), jn2 = Dot(joint_n, joint_n);
        if (rn2 > 1e-12f && jn2 > 1e-12f) {
            const float rs_t = 1.0f / sqrtf(tl2), rs_r = 1.0f / sqrtf(rn2), rs_j = 1.0f / sqrtf(jn2);
            const float cosPlane = Dot(ref_n * rs_r, joint_n * rs_j);
            Vec axis = t_ss * rs_t;
            if (Dot(joint_n, pole_ss) < 0.0f) axis = axis * -1.0f;               // rotation direction (ozz: sign bit of the dot product)
            const Q4 rotPlane = QFromAxisCos(axis, cosPlane);
            if (j.twist != 0.0f) startRot = QMul(QFromAxisAngle(t_ss * rs_t, j.twist), QMul(rotPlane, end_to_target));
            else                 startRot = QMul(rotPlane, end_to_target);
        }
    }

    // WeightOutput -------------------------------------------------------------------------------------------------------------------------
    o->start = QWeight(startRot, j.weight);
    o->mid = QWeight(midRot, j.weight);
    return true;
}

// =============================================================================================================================================
// IKAimJob  (ozz src/animation/runtime/ik_aim_job.cc, offset = 0)
//   forward : the joint-local axis that must point at the target;  up : the joint-local axis that is kept towards `pole` (a WORLD vector)
// =============================================================================================================================================
struct AimIn { Joint joint; Vec target, pole, forward, up; float weight, twist; };

inline bool Aim(const AimIn& j, Q4* out) {
    *out = QId();
    if (!j.joint.ok) return false;
    if (fabsf(Len(j.forward) - 1.0f) > 0.02f) return false;                 // ozz Validate(): forward must be normalized
    const Vec jt = ToLocalPoint(j.joint, j.target);                          // joint to target, in joint space
    const float jt2 = Dot(jt, jt);
    if (jt2 == 0.0f) return true;                                            // too close to find a direction: identity
    const Q4 toTarget = QFromVectors(j.forward, jt);
    const Vec corrected_up = QRotate(toTarget, j.up);
    const Vec pole_js = ToLocalVec(j.joint, j.pole);
    const Vec ref_n = Cross(pole_js, jt), joint_n = Cross(corrected_up, jt);
    const float rn2 = Dot(ref_n, ref_n), jn2 = Dot(joint_n, joint_n);
    Q4 q;
    if (rn2 != 0.0f && jn2 != 0.0f) {
        const float rs_t = 1.0f / sqrtf(jt2), rs_j = 1.0f / sqrtf(jn2), rs_r = 1.0f / sqrtf(rn2);
        Vec axis = jt * rs_t;
        const float cosPlane = Dot(joint_n * rs_j, ref_n * rs_r);
        if (Dot(ref_n, corrected_up) < 0.0f) axis = axis * -1.0f;
        const Q4 rotPlane = QFromAxisCos(axis, cosPlane);
        if (j.twist != 0.0f) q = QMul(QFromAxisAngle(jt * rs_t, j.twist), QMul(rotPlane, toTarget));
        else                 q = QMul(rotPlane, toTarget);
    } else q = toTarget;
    *out = QWeight(q, j.weight);
    return true;
}

// =============================================================================================================================================
// applying a correction to world-space bone matrices
// =============================================================================================================================================
// rigid rotation (world matrix W, a pure rotation) of the selected bones about `pivot`: axis rows and positions
inline void RotateBonesM3(float* mats, const bool* sel, int num, Vec pivot, const M3& W) {
    for (int i = 0; i < num; ++i) {
        if (!sel[i]) continue;
        float* m = mats + i * 16;
        for (int k = 0; k < 3; ++k) { Vec r = M3Apply(W, V(m[k * 4], m[k * 4 + 1], m[k * 4 + 2])); m[k * 4] = r.x; m[k * 4 + 1] = r.y; m[k * 4 + 2] = r.z; }
        Vec p = pivot + M3Apply(W, V(m[12] - pivot.x, m[13] - pivot.y, m[14] - pivot.z));
        m[12] = p.x; m[13] = p.y; m[14] = p.z;
    }
}
// ozz "MultiplySoATransformQuaternion": local = local * q. q lives in the joint's frame, so the world rotation is R q R^T about the joint
inline bool ApplyJointCorrection(float* mats, const int* parent, int num, int bone, Q4 q) {
    Joint J = JointFromBone(mats + bone * 16);
    if (!J.ok) return false;
    M3 W = M3Mul(M3Mul(J.R, M3FromQ4(q)), M3T(J.R));
    bool sel[64];
    SubtreeOf(parent, num, bone, sel);
    RotateBonesM3(mats, sel, num, J.p, W);
    return true;
}

// ozz ApplyLegTwoBoneIK: hip + knee corrections so the ankle reaches `target` (world). hingeLocal = knee hinge in the knee's local frame.
// pole = hinge x chain: the knee keeps pointing along the animated bend direction (ozz uses the knee's own axis for the same purpose).
inline bool SolveLegTwoBone(float* mats, const Rig& rig, int f, Vec target, Vec hingeLocal, float soften, float weight, bool* reached = 0) {
    if (reached) *reached = false;
    TwoBoneIn in;
    in.start = JointFromBone(mats + rig.hip[f] * 16);
    in.mid   = JointFromBone(mats + rig.knee[f] * 16);
    in.end   = JointFromBone(mats + rig.ankle[f] * 16);
    if (!in.start.ok || !in.mid.ok || !in.end.ok) return false;
    Vec chain = in.end.p - in.start.p;
    float cl = Len(chain);
    if (!(cl > 1e-3f)) return false;
    Vec hingeW = ToWorldVec(in.mid, hingeLocal);
    in.pole = Cross(hingeW, chain * (1.0f / cl));
    if (!(Len(in.pole) > 1e-4f)) return false;
    in.midAxis = hingeLocal; in.target = target; in.soften = soften; in.weight = weight; in.twist = 0.0f;
    TwoBoneOut out;
    if (!TwoBone(in, &out)) return false;
    if (reached) *reached = out.reached;
    if (!ApplyJointCorrection(mats, rig.parent, rig.num, rig.hip[f], out.start)) return false;
    return ApplyJointCorrection(mats, rig.parent, rig.num, rig.knee[f], out.mid);     // the knee frame was carried by the hip rotation: re-read from the matrices
}

// ozz ApplyAnkleAimIK: the ankle's "sole up" axis is aimed at (ankle + normal); the foot's heading axis is the pole (keeps the animated heading)
inline bool SolveAnkleAim(float* mats, const Rig& rig, int f, Vec normal, Vec soleUpLocal, Vec headingLocal, float weight) {
    AimIn in;
    in.joint = JointFromBone(mats + rig.ankle[f] * 16);
    if (!in.joint.ok) return false;
    in.target = in.joint.p + normal;
    in.forward = soleUpLocal; in.up = headingLocal;
    in.pole = ToWorldVec(in.joint, headingLocal);
    in.weight = weight; in.twist = 0.0f;
    Q4 q;
    if (!Aim(in, &q)) return false;
    return ApplyJointCorrection(mats, rig.parent, rig.num, rig.ankle[f], q);
}

// =============================================================================================================================================
// ozz sample maths: ankle target (UpdateAnklesTarget) and pelvis offset (UpdatePelvisOffset)
// =============================================================================================================================================
// start = ray start, hit / n = floor intersection and unit normal, footH = ankle height above the sole. Thales: the ankle target C is footH
// above the floor along the NORMAL, on the line through the ray start that is parallel to the floor-normal projection (see foot_ik_ankle.ggb)
inline bool AnkleTarget(Vec start, Vec hit, Vec n, float footH, Vec* out) {
    const float ABl = Dot(start - hit, n);                                   // length of segment AB (A = ray start, B = A projected on the floor plane's normal line)
    if (ABl == 0.0f) return false;                                           // ray perpendicular to the normal: no solution (ozz: skip the leg)
    const Vec B = start - n * ABl;
    const Vec IB = B - hit;
    const float IBl = Len(IB);
    if (IBl <= 0.0f) { *out = hit + n * footH; return true; }                // B is the intersection: only the foot height is left
    const float IHl = IBl * footH / ABl;                                     // Thales
    const Vec IH = IB * (IHl / IBl);
    *out = hit + IH + n * footH;
    return true;
}
// down = (0,0,-1). Offset of the whole skeleton so the foot that has to go down the most reaches its target. disp[i] = dot(target - ankle, down)
// of every usable leg (already weighted). Returns the offset along +Z (negative = body goes down). none = no usable leg -> 0.
inline float PelvisOffsetZ(const float* disp, const bool* usable, int n) {
    bool any = false; float best = -1e30f;
    for (int i = 0; i < n; ++i) if (usable[i] && disp[i] > best) { best = disp[i]; any = true; }
    return any ? -best : 0.0f;
}
// limits the floor normal's tilt from straight up (roofs / ramps): the horizontal part is kept, the angle is capped
inline Vec LimitTilt(Vec n, float maxDeg) {
    const float mx = maxDeg * 0.01745329252f;
    float tilt = acosf(Clampf(n.z, -1.0f, 1.0f));
    if (tilt <= mx) return n;
    Vec h = V(n.x, n.y, 0.0f); float hl = Len(h);
    if (hl < 1e-5f) return V(0.0f, 0.0f, 1.0f);
    h = h * (1.0f / hl);
    return V(h.x * sinf(mx), h.y * sinf(mx), cosf(mx));
}

// =============================================================================================================================================
// controller
// =============================================================================================================================================
struct Config {
    int   enabled        = 1;
    // --- the sample's own controls (Foot ik sample UI) ---
    int   pelvisCorrection = 1;     // "Pelvis correction"
    int   twoBone        = 1;       // "Two bone IK"
    int   aim            = 1;       // "Aim IK"
    float footHeight     = 0.0f;    // "Foot height" (m, ankle bone above the sole). 0 = measured at idle
    float weight         = 1.0f;    // "Weight"
    float soften         = 1.0f;    // "Soften" (1 = no softening)
    float rayUp          = 0.5f;    // kFootRayHeightOffset
    float rayDown        = 1.1f;    // the sample's ray is infinite; here it ends this far below the animated ankle
    // --- what GTA adds (see the header) ---
    float plantLo        = 0.05f;   // animated sole clearance (m) at / below which a foot is planted ...
    float plantHi        = 0.22f;   // ... and at / above which it swings
    float stepMaxUp      = 0.38f;   // terrain higher than this above the root's ground is a wall / ledge, not a step
    float softStepMaxUp  = 0.52f;   // v15.3.2: the same for a SOFT surface (dead body). A body lying on its side is 0.4 m high; the 0.38 rule made the foot sink into it
    float softMinNormalZ = 0.20f;   // v15.3.2: and the steepest body flank that still counts (capsule flanks are smooth, not walls)
    float minNormalZ     = 0.50f;   // steeper surfaces are walls: the leg is left alone
    float maxShift       = 0.40f;   // largest terrain correction of one ankle (m)
    float tiltMaxDeg     = 40.0f;   // limit of the floor normal's tilt
    float aimKeepAnim    = 1.0f;    // 0 = ozz (ankle up -> exact normal); 1 = keep the animated foot tilt and only add the slope (crouch / toe-off safe)
    float floorTol       = 0.010f;  // m, the hard floor lets the ankle sink this far below its surface target (animation noise)
    float pelvisDropMax  = 0.36f, pelvisRaiseMax = 0.22f;
    float weightSmooth   = 0.06f, targetSmooth = 0.06f, normalSmooth = 0.06f, pelvisSmooth = 0.10f;
    float pelvisDownSpeed = 2.5f, pelvisUpSpeed = 1.2f;   // m/s
    float targetDownSpeed = 1.6f;                         // m/s, how fast a target correction may relax (rising corrections are never delayed: no sinking)
    float minLegDrop     = 0.05f;   // ankle must hang at least this fraction of the leg length below the hip (vault, climb, ragdoll)
    float groundHold     = 0.30f;   // s, a failed root probe reuses the last good ground
    float masterIn       = 5.0f, masterOut = 9.0f;
    float lostDelay      = 0.15f;   // s, both feet far from the ground (jump / fall) before the controller fades out
    int   debug          = 0;
    // --- v15.3.5: size profile for OVERSIZED skeletons (Hulk skins), INI [FootIKBig]. Everything above is in metres for CJ's leg. ---
    int   bigEnabled     = 1;       // 0 = never scale anything (v15.3.4 behaviour for every skin)
    float bigRefLeg      = 0.938f;  // thigh + calf of CJ (m, from the log: 0.455 + 0.483). size scale = measured leg length / this
    float bigMinScale    = 1.25f;   // below this scale (CJ, fat / tall / short peds) the size profile is OFF and nothing differs from before
    float bigMaxScale    = 4.0f;    // above this the skeleton is not plausible any more: the foot IK stays off for it
    float bigFootHeight  = 0.11f;   // ankle height above the sole of a CJ-sized foot (m), scaled by the size: used until the real one is measured
    // --- v15.3.6: flat ground = hands off (INI [FootIK] FlatFix / FlatSlack / FlatBand / FlatSpan) ---
    int   flatFix        = 1;       // 0 = v15.3.5 behaviour (pull / hard floor / calibration exactly as before)
    float flatSlack      = 0.04f;   // m: on flat ground the animated sole may be this far below the plane before the hard floor lifts the ankle
    float flatBand       = 0.006f;  // m: a surface this close to the plane the animation assumed (and not tilted) is flat ground
    float flatSpan       = 0.020f;  // m: ... and real terrain (strict floor, full pull) from flatBand + flatSpan on; in between it is blended
    float uprightMin     = 0.78f;   // the foot / toe heights and the ankle frame are learned only while hip - ankle height >= this fraction of the leg (not in a crouch)
};

struct FrameIn {
    float dt;
    Vec   rootPos;              // CJ's position (ped origin)
    float rootSpeed;            // m/s horizontal
    bool  allowed;              // false: in a vehicle / jetpack / action clip / dead
    bool  noCalib = false;      // true while crouching: the pose is not a flat standing foot, do not learn the rig constants from it
    GroundFn ground;            // map + vehicles + objects + corpses
    void* gctx;
    GroundFn groundRoot;        // optional: the ground CJ physically stands on (no peds). Falls back to `ground`.
    bool (*isSoft)(void*) = nullptr;   // v15.3.2: true when the LAST ground() hit was a dead body (soft surface: different ledge / wall limits)
};

class FootIK {
public:
    Config cfg;

    struct Leg {
        bool  valid;            // a usable ray hit this frame
        float plantRaw, plant;  // 0..1 planted weight (raw / low-passed)
        float clr;              // animated sole clearance above the flat plane through the root's ground (m)
        Vec   animAnkle;        // animated ankle (world)
        Vec   hit, normal, nS;  // ray hit, floor normal (limited), smoothed normal
        Vec   ankleC;           // ozz ankle target C
        Vec   shift;            // smoothed terrain correction  C - Cflat  (+ pull to the surface)
        Vec   target;           // world target of the ankle = animAnkle + shift
        float minZ;             // lowest ankle height that keeps the sole above the surface (posture / swing guard respect it)
        bool  hasShift;
        bool  hasFloor;         // a hard floor (heel / ankle / toe ray) is known for this foot
        float clrHeel, clrToe;  // animated sole clearance of the heel (ankle) and of the toe over the flat plane
        float tw;               // v15.3.6: 0 = flat ground (animation trusted), 1 = real terrain / object under this foot
        float dz;               // v15.3.6: height of the surface under the ankle over the plane the animation assumed (m)
        bool  soft;             // the surface under the ankle is a dead body
    } leg[2];

    float masterW;              // fade of the whole controller
    float pelvisZ, pelvisZTarget;
    float g0; bool haveG0; float lastG0; float groundMissT; float rootH;
    float lostT;
    bool  active;
    int   offReason;            // 0 = active, see ReasonName

    // calibration (rig constants the ozz sample hard-codes) ----------------------------------------------------------------------------------
    struct Calib {
        Vec   kneeSum[2]; int kneeN[2], kneeBad[2]; Vec knee[2]; bool kneeOk[2];     // knee hinge axis, knee local frame
        Vec   upSum[2], fwdSum[2]; int footN[2]; Vec soleUp[2], heading[2]; bool footOk[2];   // ankle local frame: sole up / heading
        float hSum; int hN; float footHeight; bool heightOk;
        float tSum; int tN; float toeHeight;                 // toe bone height above the sole
        float legSig; float idleWait;
        int rejPose[2], rejToe[2], rejUp[2], rejHeight[2];   // why the foot calibration rejected samples (diagnostics, shown in the dump)
    } cal;

    char logBuf[512]; bool logPending;
    float dbgShift[2];

    // v15.3.5 size profile ------------------------------------------------------------------------------------------------------------------
    float  S;          // size scale: exactly 1.0f unless the skeleton is oversized (then measured leg length / CJ's, see UpdateSize)
    bool   big;        // oversized profile active
    Config eff;        // the config the controller works with: == cfg while !big, the length-valued fields x S while big
    char   sizeLog[640]; bool sizePending;
    // v15.3.6: why the feet are being held up (diagnostic, see TakeFloorLog)
    char   floorLog[700]; bool floorPending; int floorHold; float floorCool; int floorCount; float lastDt;

    FootIK() { Reset(); }
    void Reset() {
        for (int f = 0; f < 2; ++f) {
            Leg& L = leg[f];
            L.valid = false; L.plantRaw = L.plant = 0.0f; L.clr = 1.0f; L.animAnkle = V(0, 0, 0);
            L.hit = V(0, 0, 0); L.normal = L.nS = V(0, 0, 1); L.ankleC = V(0, 0, 0); L.shift = V(0, 0, 0); L.target = V(0, 0, 0);
            L.minZ = -1e9f; L.hasShift = false; L.hasFloor = false; L.clrHeel = L.clrToe = 1.0f; L.tw = 0.0f; L.dz = 0.0f; L.soft = false;
            dbgShift[f] = 0.0f;
        }
        masterW = 0.0f; pelvisZ = pelvisZTarget = 0.0f; g0 = 0.0f; haveG0 = false; lastG0 = 0.0f; groundMissT = 1e3f; rootH = 0.0f;
        lostT = 0.0f; active = false; offReason = 0; logBuf[0] = 0; logPending = false;
        S = 1.0f; big = false; eff = cfg; sizeLog[0] = 0; sizePending = false;
        floorLog[0] = 0; floorPending = false; floorHold = 0; floorCool = 0.0f; floorCount = 0; lastDt = 0.016f;
        ResetCalibration();
    }
    void ResetCalibration() {
        for (int f = 0; f < 2; ++f) {
            cal.kneeSum[f] = V(0, 0, 0); cal.kneeN[f] = 0; cal.kneeBad[f] = 0; cal.knee[f] = V(1, 0, 0); cal.kneeOk[f] = false;
            cal.upSum[f] = V(0, 0, 0); cal.fwdSum[f] = V(0, 0, 0); cal.footN[f] = 0; cal.soleUp[f] = V(0, 1, 0); cal.heading[f] = V(0, 0, 1); cal.footOk[f] = false;
        }
        cal.tSum = 0.0f; cal.tN = 0; cal.toeHeight = 0.02f; cal.hSum = 0.0f; cal.hN = 0; cal.footHeight = 0.08f; cal.heightOk = false; cal.legSig = 0.0f; cal.idleWait = 0.0f;
        for (int f = 0; f < 2; ++f) cal.rejPose[f] = cal.rejToe[f] = cal.rejUp[f] = cal.rejHeight[f] = 0;
    }
    float FootHeight() const { return cfg.footHeight > 0.0f ? cfg.footHeight : cal.footHeight; }
    float SizeScale() const { return S; }              // v15.3.5: 1.0f for every normal ped
    bool  Oversized() const { return big; }
    const char* TakeLog() { if (!logPending) return 0; logPending = false; return logBuf; }
    const char* TakeSizeLog() { if (!sizePending) return 0; sizePending = false; return sizeLog; }
    const char* TakeFloorLog() { if (!floorPending) return 0; floorPending = false; return floorLog; }   // v15.3.6
    static const char* ReasonName(int r) {
        switch (r) {
            case 0: return "active";                         case 1: return "not allowed (vehicle / jetpack / action clip / dead)";
            case 2: return "no ground under root";           case 3: return "root height above ground out of range";
            case 4: return "no usable floor hit under the feet"; case 5: return "both feet far from the ground (jump / fall / climb)";
            case 6: return "disabled";                       default: return "?";
        }
    }
    // how much of this leg's ANIMATED shape must be kept in the final pose (1 = swinging high above the ground, 0 = planted / about to land)
    float SwingKeep(int f, float swingTilt = 0.0f) const {
        const Leg& L = leg[f];
        float pl = Clampf(L.plant, 0.0f, 1.0f);
        float hi = Smooth01((L.clr - 0.07f * S) / (0.13f * S));   // v15.3.5: x S (1.0f for normal peds)
        float m = Clampf(masterW, 0.0f, 1.0f);
        return (1.0f - pl) * hi * m * (1.0f - Clampf(swingTilt, 0.0f, 1.0f));
    }
    float PlantW(int f) const { return Clampf(leg[f].plant * masterW, 0.0f, 1.0f); }
    // lowest ankle height that keeps this foot's sole above the surface (-1e9 when the leg is not being corrected)
    float MinZ(int f) const { return (leg[f].hasFloor && masterW > 0.05f) ? leg[f].minZ : -1e9f; }

    // ---------------------------------------------------------------------------------------------------------------------------------------
    // Once per game frame, on the freshly ANIMATED pose. returns 0 ok, 1 implausible skeleton
    // ---------------------------------------------------------------------------------------------------------------------------------------
    int Update(const float* mats, const Rig& rig, const FrameIn& in) {
        if (rig.num > 64 || rig.num < 8) return 1;
        const float dt = Clampf(in.dt, 0.002f, 0.08f);
        Vec H[2], K[2], A[2], T[2]; float l1[2], l2[2];
        for (int f = 0; f < 2; ++f) {
            H[f] = PosOf(mats, rig.hip[f]); K[f] = PosOf(mats, rig.knee[f]); A[f] = PosOf(mats, rig.ankle[f]); T[f] = PosOf(mats, rig.toe[f]);
            if (!Finite(H[f].x + H[f].y + H[f].z + K[f].x + K[f].y + K[f].z + A[f].x + A[f].y + A[f].z)) return 1;
            l1[f] = Len(K[f] - H[f]); l2[f] = Len(A[f] - K[f]);
            if (l1[f] < 0.1f || l2[f] < 0.1f) return 1;
        }
        // v15.3.5: how big is this skeleton compared to CJ? (S stays exactly 1.0f and eff == cfg unless it is oversized)
        if (!UpdateSize(l1, l2)) return 1;
        for (int f = 0; f < 2; ++f) if (l1[f] > 1.5f * S || l2[f] > 1.5f * S) return 1;
        { float sig = l1[0] + l2[0];   // another model (skin swap): the learned frames belong to the old skeleton
          if (cal.legSig > 0.0f && fabsf(sig - cal.legSig) > 0.08f * cal.legSig) { ResetCalibration(); }
          if (cal.legSig <= 0.0f) cal.legSig = sig; }
        if (big) {   // v15.3.5: until they are measured the foot / toe heights are those of a CJ-sized foot scaled to this skeleton (not CJ's 8 cm / 2 cm)
            if (!cal.heightOk) cal.footHeight = cfg.bigFootHeight * S;
            if (cal.tN < 20)   cal.toeHeight = 0.02f * S;
        }

        // ---- 1. character height: the ground CJ physically stands on --------------------------------------------------------------------
        haveG0 = false; offReason = 0;
        if (!cfg.enabled) offReason = 6;
        else if (!in.allowed) { offReason = 1; groundMissT = 1e3f; }
        else {
            GroundFn rg = in.groundRoot ? in.groundRoot : in.ground;
            float z, nx, ny, nz;
            if (rg && rg(in.gctx, in.rootPos.x, in.rootPos.y, in.rootPos.z + 0.5f, in.rootPos.z - 3.0f, &z, &nx, &ny, &nz)) {
                g0 = z; lastG0 = z; groundMissT = 0.0f; haveG0 = true;
            } else if (groundMissT < cfg.groundHold) { groundMissT += dt; g0 = lastG0; haveG0 = true; }   // one missed probe (tile seam, kerb edge)
            else offReason = 2;
            if (haveG0) { rootH = in.rootPos.z - g0; if (rootH < 0.25f || rootH > 2.3f) { haveG0 = false; offReason = 3; } }
        }

        // ---- 2. rays, 3. ankle targets, planted weights -----------------------------------------------------------------------------------
        const float fh = FootHeight(), th = cal.toeHeight;
        int usable = 0; float minClr = 1e9f;
        const float decay = 1.0f - expf(-dt / cfg.weightSmooth);
        for (int f = 0; f < 2; ++f) {
            Leg& L = leg[f];
            L.animAnkle = A[f]; L.valid = false; L.hasShift = false; L.hasFloor = false;
            float gate = ((H[f].z - A[f].z) < cfg.minLegDrop * (l1[f] + l2[f])) ? 0.0f : 1.0f;   // ankle level with the hip: vault / climb / ragdoll
            // Sole clearance over the flat plane the animation assumed, for the HEEL (ankle) and for the TOE. A foot planted on its toes (crouch,
            // toe-off) has its heel high: it is planted when either end touches, so the clearance is the smaller one. (v15.3 first build only
            // looked at the ankle: the crouching foot counted as planted with its ankle 6 cm "too high" and was pulled down and flattened.)
            L.clrHeel = haveG0 ? (A[f].z - fh - g0) : 1.0f;
            L.clrToe  = haveG0 ? (T[f].z - th - g0) : 1.0f;
            L.clr = fminf(L.clrHeel, L.clrToe);
            minClr = fminf(minClr, L.clr);
            float raw = 0.0f;
            if (haveG0) raw = (1.0f - Smooth01((L.clr - eff.plantLo) / (eff.plantHi - eff.plantLo))) * gate;
            L.plantRaw = raw;
            if (!haveG0 || !in.ground) { L.plant += (0.0f - L.plant) * decay; continue; }

            // ---- hard floor: three rays (heel, ankle, toe). The required ANKLE height of each is the height the sole needs at that point.
            //      A dead body / car edge under the toe only must hold the foot up even when the ankle ray misses it, and it must hold it up
            //      whatever the planted weight is (the foot lands on the surface with weight 0 and must not sink into it).
            float floorZ = -1e9f;
            Vec td = V(T[f].x - A[f].x, T[f].y - A[f].y, 0.0f); float tdl = Len(td);
            if (tdl > 0.03f * S) {
                td = td * (1.0f / tdl);
                float hz2;
                if (FloorRay(in, A[f].x - td.x * (0.08f * S), A[f].y - td.y * (0.08f * S), A[f].z, g0, &hz2)) floorZ = fmaxf(floorZ, hz2 + fh - FlatSlack(TerrainW(hz2 - g0, 1.0f)));                 // heel
                if (FloorRay(in, T[f].x, T[f].y, T[f].z, g0, &hz2)) floorZ = fmaxf(floorZ, hz2 + th + (A[f].z - T[f].z) - FlatSlack(TerrainW(hz2 - g0, 1.0f)));                          // toe
            }

            const Vec start = V(A[f].x, A[f].y, A[f].z + eff.rayUp);                    // kFootRayHeightOffset above the animated ankle, going down
            float hz, nx, ny, nz;
            bool hit = in.ground(in.gctx, A[f].x, A[f].y, start.z, A[f].z - eff.rayDown, &hz, &nx, &ny, &nz);
            const bool softHit = hit && in.isSoft && in.isSoft(in.gctx);                 // read now: EstimateNormal casts again
            Vec n = V(0, 0, 1);
            if (hit) {
                if (nz > 0.0f) n = Norm(V(nx, ny, nz));
                else if (!EstimateNormal(in, A[f].x, A[f].y, start.z, A[f].z - eff.rayDown, hz, &n, 0.12f * S)) hit = false;
            }
            if (hit && n.z < (softHit ? cfg.softMinNormalZ : cfg.minNormalZ)) hit = false;   // a wall
            if (hit && hz - g0 > (softHit ? eff.softStepMaxUp : eff.stepMaxUp)) hit = false; // a ledge CJ cannot step onto (a body is not a ledge)
            Vec C = V(0, 0, 0);
            float twA = 1.0f;                                                              // v15.3.6: 0 = flat ground under this ankle
            if (hit) {
                n = LimitTilt(n, cfg.tiltMaxDeg);
                if (!AnkleTarget(start, V(A[f].x, A[f].y, hz), n, fh, &C)) hit = false;
                else { twA = TerrainW(hz - g0, n.z); L.tw = twA; L.dz = hz - g0; L.soft = softHit; }
            }
            if (hit) floorZ = fmaxf(floorZ, C.z - FlatSlack(twA));
            if (floorZ > -1e8f) { L.hasFloor = true; L.minZ = floorZ - eff.floorTol; }
            if (!hit) { L.plant += (0.0f - L.plant) * decay; if (L.hasFloor) ++usable; continue; }

            const Vec P = V(A[f].x, A[f].y, hz);
            Vec Cflat = V(A[f].x, A[f].y, g0 + fh);                                       // the same construction on the flat ground the animation assumed
            Vec shiftT = C - Cflat;
            // a planted foot is pulled onto the surface (animated clearance / sinking up to 5 cm). L.clr is the smaller of heel and toe clearance,
            // so a foot planted on its toes is NOT pulled down by its raised heel.
            float pull = Clampf(L.clr, -0.05f * S, 0.05f * S) * Smooth01(raw) * twA;    // v15.3.6: x twA (1.0f on real terrain): on flat ground the animation is not "corrected" towards the calibrated height
            shiftT.z -= pull;
            float sl = Len(shiftT);
            if (sl > eff.maxShift) shiftT = shiftT * (eff.maxShift / sl);

            L.valid = true; L.hit = P; L.normal = n; L.ankleC = C;
            if (L.plant <= 0.001f) L.nS = n;                                              // first contact: no swing of the normal from an old value
            L.plantRaw = raw;
            L.plant += (raw - L.plant) * decay;
            // smoothed terrain correction: rises (foot has to go up) are immediate so the sole never sinks, relaxation is rate limited
            float ka = 1.0f - expf(-dt / cfg.targetSmooth);
            L.shift.x += (shiftT.x - L.shift.x) * ka; L.shift.y += (shiftT.y - L.shift.y) * ka;
            if (shiftT.z >= L.shift.z) L.shift.z = shiftT.z;
            else { float d = (shiftT.z - L.shift.z) * ka, lim = eff.targetDownSpeed * dt; if (d < -lim) d = -lim; L.shift.z += d; }
            float kn = 1.0f - expf(-dt / cfg.normalSmooth);
            L.nS = Norm(L.nS + (n - L.nS) * kn);
            L.target = A[f] + L.shift;
            L.hasShift = true;
            dbgShift[f] = L.shift.z;
            ++usable;
        }
        lastDt = dt;
        {   // v15.3.6: diagnostic - both feet held up by the hard floor for a while (flat ground: something is under them) -> one log line (rate limited)
            floorCool = fmaxf(0.0f, floorCool - dt);
            const float lift0 = leg[0].hasFloor ? leg[0].minZ - A[0].z : -1.0f, lift1 = leg[1].hasFloor ? leg[1].minZ - A[1].z : -1.0f;
            if (haveG0 && lift0 > 0.025f * S && lift1 > 0.025f * S && in.rootSpeed < 1.0f) ++floorHold; else floorHold = 0;
            if (floorHold == 20 && floorCool <= 0.0f && floorCount < 16) {
                ++floorCount; floorCool = 4.0f;
                snprintf(floorLog, sizeof floorLog, "footik: both feet are being held up by a surface for 20 frames: ankle lift L/R=%.1f/%.1f cm, surface over the root ground L/R=%.1f/%.1f cm, "
                         "dead body L/R=%d/%d, flat-weight L/R=%.2f/%.2f, root speed %.2f m/s, rootH=%.2f, clr L/R=%.3f/%.3f. On flat ground this is an object / body under the feet (see the \"foot probe\" lines)",
                         lift0 * 100.0f, lift1 * 100.0f, leg[0].dz * 100.0f, leg[1].dz * 100.0f, (int)leg[0].soft, (int)leg[1].soft, leg[0].tw, leg[1].tw, in.rootSpeed, rootH, leg[0].clr, leg[1].clr);
                floorPending = true;
            }
        }
        if (offReason == 0 && usable == 0) offReason = 4;
        // both feet far above the ground = airborne: fade out only after lostDelay (a single high kick must not switch the controller off)
        if (haveG0 && minClr > 0.45f * S) lostT += dt; else lostT = 0.0f;
        if (offReason == 0 && lostT > cfg.lostDelay) offReason = 5;
        const bool wanted = offReason == 0;
        masterW = Approach(masterW, wanted ? 1.0f : 0.0f, 0.02f, cfg.masterIn, cfg.masterOut, dt);
        active = wanted;

        // ---- 4. pelvis offset -------------------------------------------------------------------------------------------------------------
        {
            float disp[2]; bool use[2];
            for (int f = 0; f < 2; ++f) {
                use[f] = leg[f].hasShift && leg[f].plant > 0.02f;
                disp[f] = use[f] ? leg[f].plant * (-leg[f].shift.z) : 0.0f;               // dot(target - ankle, down), weighted by how planted the foot is
            }
            float oz = (cfg.pelvisCorrection && wanted) ? PelvisOffsetZ(disp, use, 2) : 0.0f;
            pelvisZTarget = Clampf(oz, -eff.pelvisDropMax, eff.pelvisRaiseMax);
            pelvisZ = Approach(pelvisZ, pelvisZTarget, cfg.pelvisSmooth, eff.pelvisUpSpeed, eff.pelvisDownSpeed, dt);
        }

        Calibrate(mats, rig, in, H, K, A, T, l1, l2, dt);
        return 0;
    }

    // ---------------------------------------------------------------------------------------------------------------------------------------
    // Every render, on the pose that is about to be drawn (the plan above is reused if the same game frame is rendered again).
    // returns 0 ok
    // ---------------------------------------------------------------------------------------------------------------------------------------
    int Apply(float* mats, const Rig& rig) {
        if (rig.num > 64 || rig.num < 8) return 3;
        if (!cfg.enabled || masterW < 0.01f) return 0;
        // pelvis: the whole skeleton moves along the ray axis, then the legs are IK-ed to their world targets
        const float oz = pelvisZ * Clampf(masterW, 0.0f, 1.0f);
        if (fabsf(oz) > 1e-4f) for (int i = 0; i < rig.num; ++i) mats[i * 16 + 14] += oz;
        const float mw = Clampf(masterW, 0.0f, 1.0f);
        for (int f = 0; f < 2; ++f) {
            const Leg& L = leg[f];
            const float w = Clampf(L.plant * masterW, 0.0f, 1.0f);
            const Vec Anow = PosOf(mats, rig.ankle[f]);
            // hard floor: whatever the planted weight, the ankle may not be below its surface target (a foot landing on a body / car / step)
            const bool needFloor = L.hasFloor && Anow.z < L.minZ - 0.002f * S;
            const bool soft = L.hasShift && w >= 0.01f;
            if (!soft && !needFloor) continue;
            // the animated foot direction BEFORE the leg is re-solved (the two-bone job rolls the foot a little with the calf)
            Vec animUpPre = V(0, 0, 1);
            if (soft && cfg.aim && cal.footOk[f] && cfg.aimKeepAnim > 0.0f) { Joint a = JointFromBone(mats + rig.ankle[f] * 16); if (a.ok) animUpPre = ToWorldVec(a, cal.soleUp[f]); }
            Vec Tb = Anow;
            if (soft) Tb = Anow + (L.target - Anow) * w;                                  // partial planting = the ankle goes that far
            if (L.hasFloor && Tb.z < L.minZ) Tb.z = Anow.z + (L.minZ - Anow.z) * mw;
            if (cfg.twoBone) {
                Vec hinge;
                if (HingeFor(mats, rig, f, &hinge)) SolveLegTwoBone(mats, rig, f, Tb, hinge, cfg.soften, needFloor ? 1.0f : cfg.weight);
            }
            if (soft && cfg.aim && cal.footOk[f]) {
                Vec n = L.nS;
                if (cfg.aimKeepAnim > 0.0f) {      // animated foot tilt + slope instead of the exact normal: a crouching / toe-off foot stays pitched
                    Vec slopeUp = M3Apply(M3FromQ4(QFromVectors(V(0, 0, 1), L.nS)), animUpPre);
                    n = Norm(L.nS + (slopeUp - L.nS) * Clampf(cfg.aimKeepAnim, 0.0f, 1.0f));
                }
                SolveAnkleAim(mats, rig, f, n, cal.soleUp[f], cal.heading[f], cfg.weight * w);
            }
        }
        return 0;
    }

    int Describe(char* buf, int n) const {
        return snprintf(buf, n, "footik v15.3.1(ozz): active=%d master=%.2f pelvisZ=%.3f g0=%.2f rootH=%.2f footH=%.3f(%s) knee cal L/R=%d/%d foot cal L/R=%d/%d "
                        "size=x%.2f(%s) flat-weight L/R=%.2f/%.2f plant L/R=%.2f/%.2f shift z L/R=%.3f/%.3f clr L/R=%.2f/%.2f reason=%s | footcal n L/R=%d/%d heel-toe L/R=%.3f/%.3f rej(pose/toe/up/height) L=%d/%d/%d/%d R=%d/%d/%d/%d",
                        (int)active, masterW, pelvisZ, g0, rootH, FootHeight(), cfg.footHeight > 0.0f ? "ini" : (cal.heightOk ? "measured" : "default"),
                        (int)cal.kneeOk[0], (int)cal.kneeOk[1], (int)cal.footOk[0], (int)cal.footOk[1],
                        S, big ? "oversized profile" : "normal", leg[0].tw, leg[1].tw, leg[0].plant, leg[1].plant, dbgShift[0], dbgShift[1], leg[0].clr, leg[1].clr, ReasonName(offReason),
                        cal.footN[0], cal.footN[1], leg[0].clrHeel - leg[0].clrToe, leg[1].clrHeel - leg[1].clrToe,
                        cal.rejPose[0], cal.rejToe[0], cal.rejUp[0], cal.rejHeight[0], cal.rejPose[1], cal.rejToe[1], cal.rejUp[1], cal.rejHeight[1]);
    }

    // knee hinge axis (knee local frame) for leg f: the calibrated one, or - before calibration - the normal of the CURRENT hip-knee-ankle plane
    // (valid whenever the knee is bent; a straight leg without calibration is left alone)
    bool HingeFor(const float* mats, const Rig& rig, int f, Vec* out) const {
        if (cal.kneeOk[f]) { *out = cal.knee[f]; return true; }
        Vec H = PosOf(mats, rig.hip[f]), K = PosOf(mats, rig.knee[f]), A = PosOf(mats, rig.ankle[f]);
        Vec d1 = K - H, d2 = A - K; Vec c = Cross(d2, d1);       // ozz sign convention: cross(calf, thigh)
        float lc = Len(c), l12 = Len(d1) * Len(d2);
        if (!(l12 > 1e-6f) || lc < 0.05f * l12) return false;
        Joint kj = JointFromBone(mats + rig.knee[f] * 16);
        if (!kj.ok) return false;
        *out = Norm(ToLocalVec(kj, c * (1.0f / lc)));
        return true;
    }

private:
    // height of the walkable surface under (x, y), starting rayUp above zRef. Same ledge rule as the ankle ray.
    bool FloorRay(const FrameIn& in, float x, float y, float zRef, float g0z, float* outZ) const {
        float z, nx, ny, nz;
        if (!in.ground(in.gctx, x, y, zRef + eff.rayUp, zRef - eff.rayDown, &z, &nx, &ny, &nz)) return false;
        const bool soft = in.isSoft && in.isSoft(in.gctx);
        if (nz > 0.0f && nz < (soft ? cfg.softMinNormalZ : cfg.minNormalZ)) return false;
        if (z - g0z > (soft ? eff.softStepMaxUp : eff.stepMaxUp)) return false;
        *outZ = z; return true;
    }
    // neighbouring samples -> normal, for ground callbacks that return no normal (map-only fallback build)
    static bool EstimateNormal(const FrameIn& in, float x, float y, float zTop, float zBot, float zc, Vec* n, float e = 0.12f) {   // e: sample spacing (m), x S for oversized skeletons
        float a, b, c, d, nx, ny, nz;
        if (!in.ground(in.gctx, x + e, y, zTop, zBot, &a, &nx, &ny, &nz) || !in.ground(in.gctx, x - e, y, zTop, zBot, &b, &nx, &ny, &nz) ||
            !in.ground(in.gctx, x, y + e, zTop, zBot, &c, &nx, &ny, &nz) || !in.ground(in.gctx, x, y - e, zTop, zBot, &d, &nx, &ny, &nz)) return false;
        (void)zc;
        *n = Norm(V(-(a - b) / (2.0f * e), -(c - d) / (2.0f * e), 1.0f));
        return true;
    }

    // ---- learning the rig constants ozz hard-codes (kKneeAxis, kAnkleForward / kAnkleUp) and the foot height --------------------------------------
    void Calibrate(const float* mats, const Rig& rig, const FrameIn& in, const Vec* H, const Vec* K, const Vec* A, const Vec* T,
                   const float* l1, const float* l2, float dt) {
        for (int f = 0; f < 2; ++f) {
            // knee hinge: normal of the hip-knee-ankle plane, expressed in the knee's frame. It is constant for a hinge joint, and the sign is
            // consistent because a knee always bends the same way (cross(calf, thigh) points the same way every frame).
            Vec d1 = K[f] - H[f], d2 = A[f] - K[f];
            Vec c = Cross(d2, d1);                                   // cross(calf, thigh): the sign ozz's mid_axis needs
            float lc = Len(c), l12 = Len(d1) * Len(d2);
            if (l12 > 1e-6f && lc > 0.12f * l12 && Dot(d1, d2) > 0.0f && cal.kneeN[f] < 80) {   // bent by > ~7 deg and less than 90 deg
                Joint kj = JointFromBone(mats + rig.knee[f] * 16);
                if (kj.ok) {
                    Vec lw = Norm(ToLocalVec(kj, c * (1.0f / lc)));
                    bool agree = cal.kneeN[f] == 0 || Dot(Norm(cal.kneeSum[f]), lw) > 0.80f;
                    if (agree) {
                        cal.kneeSum[f] = cal.kneeSum[f] + lw; ++cal.kneeN[f]; cal.kneeBad[f] = 0;
                        if (cal.kneeN[f] >= 10) {
                            bool was = cal.kneeOk[f];
                            cal.knee[f] = Norm(cal.kneeSum[f]); cal.kneeOk[f] = true;
                            if (!was) NoteCalibration();
                        }
                    } else if (++cal.kneeBad[f] > 30) { cal.kneeSum[f] = V(0, 0, 0); cal.kneeN[f] = 0; cal.kneeBad[f] = 0; cal.kneeOk[f] = false; }
                }
            }
        }
        // foot frame + foot height: both feet planted flat on flat ground and CJ idle (after a few seconds without idling, slow walking also counts)
        const bool idle = in.rootSpeed < 0.25f;
        if (idle) cal.idleWait = 0.0f; else cal.idleWait += dt;
        const bool slowOk = cal.idleWait > 3.0f && in.rootSpeed < 2.0f;
        if (!in.allowed || !haveG0 || in.noCalib) return;
        if (!(idle || slowOk)) return;
        // v15.3.6: only an UPRIGHT stance is a reference for the foot / toe height and the ankle frame. A crouch / jump charge that happens to be playing while the
        // skin stands still (idle) taught a foot height 1 - 2 cm off and a rolled ankle frame, which then showed up as lifted feet and shaking legs in every pose.
        if (cfg.flatFix && ((H[0].z - A[0].z) < cfg.uprightMin * (l1[0] + l2[0]) || (H[1].z - A[1].z) < cfg.uprightMin * (l1[1] + l2[1]))) return;
        // v15.3.5: oversized skeletons only: idle, upright, both feet level in the animated pose -> the sole plane is the root's ground (see below)
        const bool poseSole = big && idle && fabsf(rootH - 1.0f) < 0.10f && fabsf(A[0].z - A[1].z) < 0.03f * S && fabsf(T[0].z - T[1].z) < 0.03f * S;
        for (int f = 0; f < 2; ++f) {
            const Leg& L = leg[f];
            // v15.3.1: the FOOT FRAME (sole-up / heading in the ankle's local frame) is learned from the ANIMATED pose only. The mats are the
            // freshly animated, pre-IK pose, which assumes flat ground whatever the terrain is, so no floor hit / normal / hit.z is needed.
            // (v15.3 required a flat valid floor hit AND |heelClr - toeClr| < 3.5 cm computed with the DEFAULT foot / toe heights. When the
            // default heights were a bit off, that gate never passed, so the heights were never measured either: a catch-22. footOk stayed 0,
            // the ankle aim IK was skipped for good and the shoes stayed locked to the animation on slopes and uneven ground.)
            // Pose-flat test: the heel and toe clearances over the animation's flat plane agree. Loose before the heights are measured.
            const float flatTol = ((cal.heightOk && cal.tN >= 20) ? (slowOk && !idle ? 0.025f : 0.040f) : 0.07f) * S;
            const bool poseFlat = fabsf(L.clrHeel) < 0.10f * S && fabsf(L.clrToe) < 0.10f * S && fabsf(L.clrHeel - L.clrToe) <= flatTol;
            if (cal.footN[f] < 60) {
                if (!poseFlat) { ++cal.rejPose[f]; }
                else {
                    Joint aj = JointFromBone(mats + rig.ankle[f] * 16);
                    if (!aj.ok) continue;
                    Vec up = Norm(ToLocalVec(aj, V(0, 0, 1)));                                // the sole's normal in the flat animated pose = world up
                    Vec toe = V(T[f].x - A[f].x, T[f].y - A[f].y, 0.0f);                       // foot heading: toe direction, horizontal
                    if (Len(toe) < 0.04f * S) { ++cal.rejToe[f]; continue; }
                    Vec hd = Norm(ToLocalVec(aj, Norm(toe)));
                    hd = hd - up * Dot(hd, up);
                    if (Len(hd) < 0.3f) { ++cal.rejToe[f]; continue; }
                    hd = Norm(hd);
                    if (cal.footN[f] > 0 && (Dot(Norm(cal.upSum[f]), up) < 0.9f)) {
                        ++cal.rejUp[f];
                        if (cfg.flatFix && cal.footOk[f]) continue;        // v15.3.6: already learned: an odd pose is ignored (it threw the frame away and switched the aim IK off / on)
                        cal.upSum[f] = V(0, 0, 0); cal.fwdSum[f] = V(0, 0, 0); cal.footN[f] = 0; cal.footOk[f] = false;
                    }
                    cal.upSum[f] = cal.upSum[f] + up; cal.fwdSum[f] = cal.fwdSum[f] + hd; ++cal.footN[f];
                    if (cal.footN[f] >= 15) {
                        bool was = cal.footOk[f];
                        Vec u = Norm(cal.upSum[f]); Vec h = Norm(cal.fwdSum[f]); h = h - u * Dot(h, u);
                        if (Len(h) > 0.3f) { cal.soleUp[f] = u; cal.heading[f] = Norm(h); cal.footOk[f] = true; if (!was) NoteCalibration(); }
                    }
                }
            }
            // foot / toe HEIGHT above the sole: this one does need the real floor, which must be flat and the one CJ stands on.
            // No heel-toe gate (it used the defaults being measured); the plausible ranges below reject bad samples.
            // v15.3.5 (oversized skeletons only): the sole's surface height. Normally the flat floor hit under the foot. A big skin that is put on
            // (or spawns) on a slope / uneven ground never sees such a hit, so its foot height would stay at the default for ever: while IDLE the
            // animated pose stands flat on the plane through the root's ground (g0) and both soles are on it, which gives the same number.
            const bool floorOk = !(!L.valid || L.normal.z < 0.985f || fabsf(L.hit.z - g0) > 0.03f * S);
            float soleZ = L.hit.z;
            if (!floorOk) {
                if (!poseSole) { ++cal.rejHeight[f]; continue; }
                soleZ = g0;
            }
            if (cal.tN < 120) {                                                           // toe bone height above the sole
                float tg = T[f].z - soleZ;
                if (tg > -0.02f * S && tg < 0.15f * S) { cal.tSum += tg; ++cal.tN; if (cal.tN >= 20) cal.toeHeight = cal.tSum / (float)cal.tN; }
            }
            if (cal.hN < 120) {                                                           // ankle height above the sole (flat ground, idle)
                float hgt = L.animAnkle.z - soleZ;
                if (hgt > 0.03f * S && hgt < 0.20f * S) {
                    cal.hSum += hgt; ++cal.hN;
                    if (cal.hN >= 20) { cal.footHeight = cal.hSum / (float)cal.hN; if (!cal.heightOk) { cal.heightOk = true; NoteCalibration(); } }
                }
            }
        }
    }
    // v15.3.6: 0 = flat ground (the surface is within flatBand of the plane the animation assumed and not tilted), 1 = real terrain / object (from flatBand + flatSpan on)
    float TerrainW(float dz, float nz) const {
        if (!cfg.flatFix) return 1.0f;
        const float w = Smooth01((fabsf(dz) - eff.flatBand) / fmaxf(eff.flatSpan, 1e-4f));
        const float sn = sqrtf(fmaxf(0.0f, 1.0f - nz * nz));                               // sine of the tilt: > ~3 deg starts to count, a slope of ~8 deg is terrain
        const float wn = Smooth01((sn - 0.05f) / 0.08f);
        return fmaxf(w, wn);
    }
    float FlatSlack(float tw) const { return cfg.flatFix ? eff.flatSlack * (1.0f - tw) : 0.0f; }
    // v15.3.5: size of the skeleton relative to CJ, from the animated leg (bone lengths are constant, so this is the same every frame).
    // Returns false when the skeleton is too big to be plausible (the controller skips the frame). Normal peds: big = false, S = 1.0f,
    // eff = cfg verbatim -> every later  x S  is an exact  x 1.0f.
    bool UpdateSize(const float* l1, const float* l2) {
        float r = 1.0f;
        if (cfg.bigEnabled && cfg.bigRefLeg > 0.1f) r = 0.5f * (l1[0] + l2[0] + l1[1] + l2[1]) / cfg.bigRefLeg;
        const float enter = fmaxf(cfg.bigMinScale, 1.05f), leave = 1.0f + (enter - 1.0f) * 0.6f;      // hysteresis: a skin right at the limit cannot flip every frame
        const bool nowBig = cfg.bigEnabled && (big ? r >= leave : r >= enter);
        if (nowBig && r > cfg.bigMaxScale) return false;
        const bool was = big;
        big = nowBig;
        S = big ? r : 1.0f;
        eff = cfg;
        if (big) {
            eff.rayUp *= S; eff.rayDown *= S; eff.plantLo *= S; eff.plantHi *= S; eff.stepMaxUp *= S; eff.softStepMaxUp *= S; eff.maxShift *= S;
            eff.flatSlack *= S; eff.flatBand *= S; eff.flatSpan *= S;
            eff.floorTol *= S; eff.pelvisDropMax *= S; eff.pelvisRaiseMax *= S; eff.pelvisDownSpeed *= S; eff.pelvisUpSpeed *= S; eff.targetDownSpeed *= S;
        }
        if (big != was) {
            ResetCalibration();      // another class of skeleton: rig constants and defaults of the old one do not apply
            if (big)
                snprintf(sizeLog, sizeof sizeLog, "footik: OVERSIZED skeleton (leg %.3f m = x%.2f CJ, threshold x%.2f): size profile ON - ray %.2f up / %.2f down, plant clearance %.2f-%.2f m, "
                         "max step %.2f m (soft %.2f), max ankle shift %.2f m, pelvis drop %.2f / raise %.2f m, default foot height %.3f m until measured (CJ-sized skins are not affected)",
                         r * cfg.bigRefLeg, r, enter, eff.rayUp, eff.rayDown, eff.plantLo, eff.plantHi, eff.stepMaxUp, eff.softStepMaxUp, eff.maxShift, eff.pelvisDropMax, eff.pelvisRaiseMax, cfg.bigFootHeight * S);
            else
                snprintf(sizeLog, sizeof sizeLog, "footik: normal-sized skeleton (leg %.3f m = x%.2f CJ): size profile OFF (CJ behaviour)", r * cfg.bigRefLeg, r);
            sizePending = true;
        }
        return true;
    }
    void NoteCalibration() {
        snprintf(logBuf, sizeof logBuf, "footik: calibrated from the animated pose: knee hinge L/R=%d/%d, ankle frame L/R=%d/%d, foot height %.3f m (%s), toe height %.3f m; "
                 "sole-up local L=(%.2f,%.2f,%.2f) R=(%.2f,%.2f,%.2f) heading local L=(%.2f,%.2f,%.2f) R=(%.2f,%.2f,%.2f) knee axis local L=(%.2f,%.2f,%.2f) R=(%.2f,%.2f,%.2f)",
                 (int)cal.kneeOk[0], (int)cal.kneeOk[1], (int)cal.footOk[0], (int)cal.footOk[1], FootHeight(), cal.heightOk ? "measured" : "default", cal.toeHeight,
                 cal.soleUp[0].x, cal.soleUp[0].y, cal.soleUp[0].z, cal.soleUp[1].x, cal.soleUp[1].y, cal.soleUp[1].z,
                 cal.heading[0].x, cal.heading[0].y, cal.heading[0].z, cal.heading[1].x, cal.heading[1].y, cal.heading[1].z,
                 cal.knee[0].x, cal.knee[0].y, cal.knee[0].z, cal.knee[1].x, cal.knee[1].y, cal.knee[1].z);
        logPending = true;
    }
};


// ---------------------------------------------------------------------------------------------
// v14: FEET-DRIVEN POSTURE (procedural, works on top of whatever the game animates)
//   * whole-body lean: every bone is rotated about the support point under the planted feet (roll about the facing axis, pitch about
//     the right axis), then each leg is re-solved by two-bone IK so a planted foot stays exactly where the animation put it. The legs
//     therefore lean too (as in the reference GIF) instead of only the upper body bending at the waist.
//   * hip lead: the pelvis (and everything above) yaws about the vertical axis through the pelvis; planted feet stay put.
//   * drop: sprint crouch, the pelvis sinks, knees bend, feet stay planted.
// Swing feet follow the rotated body. Foot / toe orientation: planted = as animated, swing = follows the body (blended by plant weight).
// ---------------------------------------------------------------------------------------------
struct Posture {
    float rollDeg = 0.0f;    // + = lean to the right of the facing direction
    float pitchDeg = 0.0f;   // + = lean forward
    float hipYawDeg = 0.0f;  // + = counter-clockwise seen from above (left)
    float drop = 0.0f;       // m, pelvis sinks
    float plant[2] = { 1.0f, 1.0f };
    float swingTilt = 0.0f;   // v14.3: 0..1 how much of the body rotation a SWINGING leg follows (0 = keeps its animated orientation, 1 = rotates rigidly with the body like v14)
    float minZ[2] = { -1e9f, -1e9f };   // v14.2: lowest allowed ankle height per foot (from FootIK::Leg::minZ): a landing foot must never be pushed into the ground by the crouch / lean
    float pivotHeight = 0.0f;   // m above the sole where the lean pivots (0 = sole; a higher pivot moves the hips less)
    Vec   hinge[2] = { V(1, 0, 0), V(1, 0, 0) };   // v15.3: knee hinge axis (knee local frame) for the ozz two-bone re-solve of a planted leg
    bool  hingeOk[2] = { false, false };
};

inline void BlendOrthoRows(float* dst, const float* rot, const float* orig, float t) {
    // dst rows 0..2 (stride 4) = orthonormalised lerp(rot, orig, t)
    Vec r0 = V(0, 0, 0), r1 = V(0, 0, 0);
    Vec a0 = V(rot[0], rot[1], rot[2]), b0 = V(orig[0], orig[1], orig[2]);
    Vec a1 = V(rot[4], rot[5], rot[6]), b1 = V(orig[4], orig[5], orig[6]);
    Vec a2 = V(orig[8], orig[9], orig[10]);
    r0 = a0 * (1.0f - t) + b0 * t; r1 = a1 * (1.0f - t) + b1 * t;
    float l0 = Len(r0); if (l0 < 1e-5f) return;
    r0 = r0 * (1.0f / l0);
    r1 = r1 - r0 * Dot(r1, r0);
    float l1 = Len(r1); if (l1 < 1e-5f) return;
    r1 = r1 * (1.0f / l1);
    Vec r2 = Cross(r0, r1);
    if (Dot(r2, a2) < 0.0f) r2 = r2 * -1.0f;
    dst[0] = r0.x; dst[1] = r0.y; dst[2] = r0.z; dst[4] = r1.x; dst[5] = r1.y; dst[6] = r1.z; dst[8] = r2.x; dst[9] = r2.y; dst[10] = r2.z;
}

// returns 0 ok. Call AFTER FootIK::Apply (the planted ankles it leaves are the ones kept in place).
inline int ApplyPosture(float* mats, const Rig& rig, const Posture& p, Vec fwdIn, float ankleH) {
    if (rig.num > 64 || rig.num < 8) return 3;
    if (!Finite(p.rollDeg + p.pitchDeg + p.hipYawDeg + p.drop)) return 4;
    if (fabsf(p.rollDeg) + fabsf(p.pitchDeg) + fabsf(p.hipYawDeg) < 0.05f && fabsf(p.drop) < 0.002f) return 0;
    const float D2R = 0.01745329252f;
    Vec fwd = Norm2D(fwdIn, V(0, 1, 0)), right = V(fwd.y, -fwd.x, 0.0f);
    float footM[2][16], toeM[2][16]; Vec A0[2], T0[2];
    for (int f = 0; f < 2; ++f) {
        memcpy(footM[f], mats + rig.ankle[f] * 16, 64); memcpy(toeM[f], mats + rig.toe[f] * 16, 64);
        A0[f] = PosOf(mats, rig.ankle[f]); T0[f] = PosOf(mats, rig.toe[f]);
    }
    bool all[64];
    for (int i = 0; i < rig.num; ++i) all[i] = true;
    Vec pel = PosOf(mats, rig.pelvis);
    if (p.drop > 0.0005f) { for (int i = 0; i < rig.num; ++i) mats[i * 16 + 14] -= p.drop; pel.z -= p.drop; }
    if (fabsf(p.hipYawDeg) > 0.05f) RotateBones(mats, all, rig.num, pel, V(0, 0, 1), p.hipYawDeg * D2R);
    if (fabsf(p.rollDeg) + fabsf(p.pitchDeg) > 0.05f) {
        float w0 = p.plant[0] + 0.02f, w1 = p.plant[1] + 0.02f;
        Vec P = (A0[0] * w0 + A0[1] * w1) * (1.0f / (w0 + w1));
        P.z = fminf(A0[0].z, A0[1].z) - ankleH + p.pivotHeight;
        if (fabsf(p.rollDeg) > 0.02f)  RotateBones(mats, all, rig.num, P, fwd, p.rollDeg * D2R);
        if (fabsf(p.pitchDeg) > 0.02f) RotateBones(mats, all, rig.num, P, right, -p.pitchDeg * D2R);
    }
    // v14.1: a SWINGING leg keeps (most of) its animated world orientation: the pelvis yaws / leans, the kicked-up leg does not sweep sideways or
    // lift with it (screenshots: awkward leg bend while sprinting). Exact inverse of the body rotation, in reverse order, about the hip.
    for (int f = 0; f < 2; ++f) {
        float sw = (1.0f - Clampf(p.plant[f], 0.0f, 1.0f)) * 0.95f * (1.0f - Clampf(p.swingTilt, 0.0f, 1.0f));
        if (sw < 0.02f) continue;
        bool sel[64];
        SubtreeOf(rig.parent, rig.num, rig.hip[f], sel);
        Vec hp = PosOf(mats, rig.hip[f]);
        if (fabsf(p.pitchDeg) > 0.02f)  RotateBones(mats, sel, rig.num, hp, right,  p.pitchDeg * sw * D2R);
        if (fabsf(p.rollDeg) > 0.02f)   RotateBones(mats, sel, rig.num, hp, fwd,   -p.rollDeg * sw * D2R);
        if (fabsf(p.hipYawDeg) > 0.05f) RotateBones(mats, sel, rig.num, hp, V(0, 0, 1), -p.hipYawDeg * sw * D2R);
    }
    for (int f = 0; f < 2; ++f) {
        float pl = Clampf(p.plant[f], 0.0f, 1.0f);
        Vec Ar = PosOf(mats, rig.ankle[f]), Tr = PosOf(mats, rig.toe[f]);
        Vec target = Ar + (A0[f] - Ar) * pl;
        if (target.z < p.minZ[f]) target.z = p.minZ[f];
        float rotFoot[16], rotToe[16];
        memcpy(rotFoot, mats + rig.ankle[f] * 16, 64); memcpy(rotToe, mats + rig.toe[f] * 16, 64);
        if (Len(target - Ar) > 0.002f)       // v14.1: a swinging leg just follows the rotated body, its animated knee bend is kept untouched
            if (p.hingeOk[f]) SolveLegTwoBone(mats, rig, f, target, p.hinge[f], 1.0f, 1.0f);   // v15.3: ozz IKTwoBoneJob (was the v9 LegIk)
        Vec Af = PosOf(mats, rig.ankle[f]);
        float* fm = mats + rig.ankle[f] * 16; float* tm = mats + rig.toe[f] * 16;
        BlendOrthoRows(fm, rotFoot, footM[f], pl);
        BlendOrthoRows(tm, rotToe, toeM[f], pl);
        Vec rel = (Tr - Ar) * (1.0f - pl) + (T0[f] - A0[f]) * pl;
        SetPos(mats, rig.toe[f], Af + rel);
    }
    return 0;
}

// ---------------------------------------------------------------------------------------------
// v14.2: SWING-LEG GUARD. Screenshots (running down a hill / sprinting) keep showing the swinging leg straight and flung high. Whatever
// distorts it (IK solve, lean, hip yaw), the animation's own swing is correct, so while a foot is well above the ground its leg is put back to the
// animated bone orientations, translated to wherever the final hip is. Snapshot = the freshly animated pose, Restore = last step of the chain.
// ---------------------------------------------------------------------------------------------
struct LegSnap {
    bool valid;
    int  n[2];
    int  idx[2][12];
    float m[2][12][16];
    LegSnap() : valid(false) { n[0] = n[1] = 0; }
};
inline void SnapLegs(LegSnap& s, const float* mats, const Rig& rig) {
    s.valid = false;
    if (rig.num > 64 || rig.num < 8) return;
    for (int f = 0; f < 2; ++f) {
        bool sel[64];
        SubtreeOf(rig.parent, rig.num, rig.hip[f], sel);
        s.n[f] = 0;
        for (int i = 0; i < rig.num && s.n[f] < 12; ++i)
            if (sel[i]) { s.idx[f][s.n[f]] = i; memcpy(s.m[f][s.n[f]], mats + i * 16, 64); ++s.n[f]; }
    }
    s.valid = true;
}

// ---------------------------------------------------------------------------------------------
// v15: the restore is now a FORWARD-KINEMATICS BLEND, not a per-bone lerp.
//   v14.2-v14.4 lerped every bone's POSITION and ORIENTATION separately between the current and the animated leg. Two valid leg poses lerped
//   bone by bone are not a valid leg: bone lengths shrink, and the knee angle / knee direction can jump (the log: knee 96 -> 135-145 deg,
//   pole 111-160 deg, "pulled back 1.00" over and over = the leg popping between two shapes every few frames).
//   Now: the thigh takes slerp(current world orientation, animated world orientation, keep) (so the swinging leg still follows only a share
//   of the body tilt), and every lower bone takes slerp of its LOCAL rotation (relative to its parent). Positions are rebuilt by FK with the
//   animated bone offsets, so bone lengths are exact and the knee flexion always lies between the current and the animated flexion.
// ---------------------------------------------------------------------------------------------


// keep[f] in 0..1 (FootIK::SwingKeep). Returns number of legs touched.
inline int RestoreSwingLegs(float* mats, const Rig& rig, const LegSnap& s, const float keep[2], const float* minZ = 0, float sizeScale = 1.0f) {
    if (!s.valid || rig.num > 64) return 0;
    int touched = 0;
    for (int f = 0; f < 2; ++f) {
        float k = keep[f];
        if (!(k > 0.01f) || s.n[f] < 1) continue;
        if (!Finite(k)) continue;
        if (k > 1.0f) k = 1.0f;
        int h = s.idx[f][0];
        if (h != rig.hip[f]) continue;
        const int n = s.n[f];
        // position of each subtree bone's parent inside the subtree (-1 = the hip itself)
        int par[12]; bool ok = true;
        par[0] = -1;
        for (int j = 1; j < n && ok; ++j) {
            int pj = rig.parent[s.idx[f][j]]; par[j] = -1;
            for (int q = 0; q < j; ++q) if (s.idx[f][q] == pj) { par[j] = q; break; }
            if (par[j] < 0) ok = false;
        }
        if (!ok) continue;
        M3 An[12], Cu[12], An0[12]; float fl[12], flC[12];
        for (int j = 0; j < n; ++j) {
            An[j] = M3FromBone(s.m[f][j]); Cu[j] = M3FromBone(mats + s.idx[f][j] * 16);
            An0[j] = An[j];
            if (!M3Ortho(An[j], &fl[j]) || !M3Ortho(Cu[j], &flC[j])) { ok = false; break; }
        }
        if (!ok) continue;
        // bone offsets in the parent's animated frame (constant bone lengths)
        Vec off[12];
        for (int j = 1; j < n; ++j) {
            Vec pa = V(s.m[f][j][12], s.m[f][j][13], s.m[f][j][14]), pp = V(s.m[f][par[j]][12], s.m[f][par[j]][13], s.m[f][par[j]][14]);
            off[j] = M3Apply(M3T(An[par[j]]), pa - pp);
        }
        Vec hipNow = PosOf(mats, h);
        M3 N[12]; Vec P[12];
        N[0] = M3Slerp(Cu[0], An[0], k);                    // thigh: world orientation, the swinging leg keeps (1-tilt) of the body rotation off it
        P[0] = hipNow;
        for (int j = 1; j < n; ++j) {
            M3 Lc = M3Mul(M3T(Cu[par[j]]), Cu[j]);          // local rotations
            M3 La = M3Mul(M3T(An[par[j]]), An[j]);
            M3 Lb = M3Slerp(Lc, La, k);
            N[j] = M3Mul(N[par[j]], Lb);
            P[j] = P[par[j]] + M3Apply(N[par[j]], off[j]);
        }
        for (int j = 0; j < n; ++j) {
            M3 W = N[j];
            if (fl[j] < 0.0f) for (int i = 0; i < 3; ++i) W.r[i][2] = -W.r[i][2];   // put the original reflection back
            float* cur = mats + s.idx[f][j] * 16;
            M3ToBone(cur, W); cur[12] = P[j].x; cur[13] = P[j].y; cur[14] = P[j].z;
        }
        if (minZ) {   // never leave the ankle below the surface: lift knee / ankle / toe (not the hip) by the missing height (<= 25 cm x size scale)
            int a = rig.ankle[f];
            float dz = minZ[f] - mats[a * 16 + 14];
            if (dz > 0.0f && dz < 0.5f * sizeScale) { if (dz > 0.25f * sizeScale) dz = 0.25f * sizeScale; for (int j = 1; j < n; ++j) mats[s.idx[f][j] * 16 + 14] += dz; }   // v15.3.5: x size scale (1.0f for normal peds)
        }
        ++touched;
    }
    return touched;
}

}   // namespace mmik
