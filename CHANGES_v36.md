# v36 (AttachSync) + v15.3.3 (Motion Matching)  -  what changed and why

Both builds have to be installed together (new export MM_GetPoseDelta2). Old AttachSync + new MM, or the reverse, still work but without the new parts.
I could not run GTA here: the C++ of both plugins is NOT compiled in my environment (no Plugin SDK). Only the SDK-free headers and their unit tests were built and run (all pass).

## AttachSync v36 (main.cpp, mm_follow.h)
1. Motion Matching is asked for the player's pose ONCE per frame, first thing at render time (PrepareMmPose), no longer only when something is grabbed.
2. The glow-eye / bone-corona skin refresh now happens BEFORE Motion Matching and never after it.
   Before: refresh after MM => MM's lean / tilt / foot-IK was thrown away and MM processed the pose a second time (jitter + eyes on the un-leaned head).
   Now bone coronas read the pose that is really drawn, so they follow body lean, tilt and head turn.
3. Held object (hold task) is moved with the HAND bone even when the engine also lists it as attached to the player (it used the pelvis, wrong by up to ~0.5 m under lean).
4. Yaw of a playing turn clip (turn-in-place) is now followed by things placed from the entity matrix (it is inside "pre", so pre->post never contained it).
5. The "raw/post" guess is gone (always raw; MotionMatchingAutoSpace=1 brings it back). It flipped on noise whenever foot IK moved the pelvis.
6. Corrections can no longer accumulate: if the engine did not rewrite an entity's matrix, last frame's correction is taken back first.
7. MotionMatchingAllAttached now defaults to 1 (objects attached to the player follow too). New INI keys: MotionMatchingClipYaw=1, MotionMatchingAutoSpace=0.

## Motion Matching v15.3.3 (main.cpp, mm_legmatch.h)
1. New export MM_GetPoseDelta2 (pre/post + turn-clip yaw + display yaw, size-checked).
2. Dead-body ground ("standing on an invisible thing"):
   - body thickness x0.85 ([Corpse] BodyThickness, new key so an old INI cannot override it),
   - feet sink 4.5 cm into a body ([Corpse] SoftSink),
   - peds that are attached to something (carried / grabbed by another mod) are no longer used as ground. A grabbed body next to CJ was a platform in the air.
   Tuning: still too high -> lower BodyThickness (0.75) / raise SoftSink (0.06). Sinking in -> the opposite.

## INI files (included)
- MotionMatching.ini: [Corpse] gets BodyThickness=0.85 and SoftSink=0.045 (your old INI listed the old values explicitly, so only new keys can take effect). Replace your file with this one.
- AttachSync.ini: now has the [AttachSync] header (without it none of the keys were read) plus MotionMatchingClipYaw and MotionMatchingAutoSpace.

## v36.2 (AttachSync) + v15.3.4 (Motion Matching) - grabbed ped drifts forward / swings sideways on A, D and mouse
Install BOTH (new export MM_SetCarry). AttachSync v36.2 alone still works, MotionMatching v15.3.4 alone also fixes a ped that is attached straight to the player.

Cause: every posture effect of Motion Matching moves the SKELETON at render time: speed / acceleration lean (your INI: SpeedLeanDeg 22 + MaxPitchDeg 12 = up to ~34 deg forward at a sprint),
roll (MaxRollDeg 20), sprint drop, feet lean, A / D steering, the mouse-driven yaw of hips / torso / head, slope lean, and the display-yaw lag that rotates the WHOLE skeleton about the pelvis
while you steer. A grabbed ped hangs off the entity matrix / the hand bone as the ENGINE saw it, before any of that. AttachSync could only ESTIMATE the difference (and which version of the hand
bone the engine read), and with 20-30 deg of lean the hand moves 0.2-0.3 m, so any estimate error was visible: forward drift when sprinting, sideways swing on A / D / mouse.

Fix: while something is grabbed, Motion Matching stops moving the skeleton relative to the animation, so the skeleton the engine used and the one that is drawn are the same and there is nothing left to estimate.
1. AttachSync: every frame it already knows whether a ped / vehicle hangs below a branch of the player or of the held hub object; it now reports that through MM_SetCarry (INI: MotionMatchingCarryCalm=1).
2. Motion Matching: new [Carry] section. While carrying, ALL BodyLean channels are scaled by LeanScale (default 0 = off): speed / accel lean, roll / pitch, sprint drop, feet lean, A / D steering, mouse yaw of
   hips / torso / head, slope lean. The display-yaw lag and turn-in-place clips are switched off (the model follows the heading at once, like vanilla). Fade in/out FadeTime=0.15 s, ReleaseDelay=0.35 s
   (a mod that re-attaches the ped for a frame cannot make it flicker). Foot IK stays on. A report from AttachSync older than 0.3 s is ignored, so nothing can stay stuck.
   Motion Matching also finds a ped attached to the player (directly or through a chain) by itself.
Tuning (MotionMatching.ini [Carry]): LeanScale=0.3 keeps 30 % of the lean while carrying (small drift can come back); KeepTurnLag=1 keeps the turn lag; Enabled=0 = old behaviour.
Log lines to look for: MotionMatching.log "carry: something is grabbed / carried (reported by AttachSync | own scan ...)" and AttachSync.log "Motion Matching carry calm ON" and the MMCARRY line.

Verified here: mm_carry.h (new, SDK-free) unit test .tools/test_carry.cpp passes; the new main.cpp functions were extracted verbatim and compiled / run against mocks of the SDK types
(own scan, ped -> hub -> player chain, unrelated attachments ignored, stale report expiry, Enabled=0, null pool); all existing offline tests still pass.
NOT verified: the two plugins were not built with the Plugin SDK and not run in GTA here. If the CI build fails, send the first compiler error; the new code is the block marked "v15.3.4 [Carry]" in MotionMatching main.cpp and "v36.2" in AttachSync main.cpp.

## v15.3.5 (Motion Matching) - foot IK on oversized skins (Hulk) on uneven ground
Install: MotionMatching.asi + MotionMatching.ini (new [FootIKBig] section). AttachSync is not involved.

Cause (from your MotionMatching.log, the Hulk session): `footH=0.080(default)`, `foot cal 0/0`, `rej(height)` and `rej(pose)` counting up EVERY frame, shifts of -0.38 / +0.24 m (the 0.40 m limit) flipping sign
frame to frame. The foot IK is tuned in metres for CJ's 0.94 m leg: the foot height was only accepted between 3 and 20 cm, the flat-pose test that learns the ankle frame used the (wrong) 8 cm default,
the ray / plant window / step limit (0.38 m) / ankle shift limit (0.40 m) / pelvis drop (0.36 m) were CJ sized. On a skeleton ~2x CJ the height was never measured, so the ankle frame was never learned
either (each needed the other), the planted feet were judged as swinging, a Hulk-sized step counted as a wall (feet sank into it) and the pelvis could not sink far enough on a drop.

Fix (separate size profile, mm_footik.h FootIK::UpdateSize): the controller measures the animated leg length (thigh + calf) and compares it with CJ's (0.938 m, from the log). ONLY when it is
>= 1.25x CJ's does the profile switch on and every length is multiplied by that factor: ray up / down, plant clearance window, step limits (also the soft / dead-body one), ankle shift limit, floor tolerance,
pelvis drop / raise and their speeds, the foot / toe height measuring windows, the flat-pose tolerances, the heel ray, the normal-estimation spacing, the swing-leg lift limit, the foot radius used on dead bodies.
Until measured, the foot height is 0.11 m x size instead of CJ's 8 cm, and while the skin stands still the foot height is also measured from the animated pose, so a big skin put on (or spawned) on a slope /
uneven ground calibrates too (CJ-sized skins keep their old flat-ground-only measurement). A skeleton more than x4 CJ's is treated as implausible (foot IK off). Skeleton class changes re-calibrate.

CJ and every normal skin: scale is exactly 1.0f and the config is copied verbatim, so every code path and every number is the same as in v15.3.4. Proven by tools/test_footik_regress.cpp: the old and the new header
give bit-identical bone matrices and controller state for rigs of 0.85 - 1.24x CJ on flat ground, stairs, slope, cold start, rolling ground, downhill and a walk over a step (413 checkpoints, cmp = identical).
[FootIKBig] Enabled=0 gives the old behaviour for every skin (also verified bit-identical).

INI (new section [FootIKBig]): Enabled=1, RefLegLength=0.938, MinScale=1.25, MaxScale=4.0, DefaultFootHeight=0.11. [FootIK] FootHeight set explicitly is used as given (not scaled).
Log lines to look for: "foot IK v15.3.5 [FootIKBig]" at start, "footik: OVERSIZED skeleton (leg ... = x..)" with the scaled limits when a big skin is detected, and "size=x.. (oversized profile)" in the F9 dump.

Verified here (SDK-free offline): new tools/test_footik_big.cpp - the same synthetic rig scaled x1.0 / 1.6 / 2.0 / 2.6 / 3.2: flat calibration, stairs, downhill, slope, cold start on a slope, standing on
rolling ground (no sinking, steady) and a walk over a step. The ORIGINAL header fails 33 of these (never calibrates from x2.6, floats / sinks, feet sink into a step); the new one passes all 139.
test_footik (3729), test_v15, test_v152 and test_corpse still pass.
NOT verified: main.cpp was not built with the Plugin SDK and nothing was run in GTA here. If the CI build fails send the first compiler error; the new code is marked "v15.3.5" in main.cpp (INI keys, two log lines,
corpse foot radius, RestoreSwingLegs argument) and in mm_footik.h (Config, UpdateSize, Calibrate, the x S spots). Not changed on purpose: lean pivot height / sprint drop ([BodyLean]) keep their CJ values.
If the Hulk still misbehaves, send MotionMatching.log after standing on uneven ground with it (the OVERSIZED line gives the measured leg length; the F9 dump shows foot height and calibration counters).

## v15.3.6 (Motion Matching) - foot IK: no shaking legs, no "invisible object" on flat ground
Install: MotionMatching.asi + MotionMatching.ini ([FootIK] gets FlatFix / FlatSlack / FlatBand / FlatSpan / UprightMin).

Cause (your F9 dump, frame 7057): a plain standing idle on flat ground (g0=3.83, plant 1.00/1.00, clr -0.01/-0.01) already had `shift z L/R=0.016/0.011` and `pelvisZ=0.013`: the foot IK lifted both
ankles 1 - 1.6 cm and the whole body 1.3 cm on FLAT ground. The planted-foot "pull" and the hard floor (heel / ankle / toe rays) compared the ANIMATED sole with the CALIBRATED foot / toe height, so on flat
ground they corrected nothing but the difference between the pose and the calibration:
 * any pose that sits lower than the calibrated height (a crouch / jump charge with the feet pressed into the floor, toes bent down) got both ankles lifted at full weight = "standing on an invisible object",
   suddenly, when the animation reaches that pose;
 * any animated foot motion near the floor was "corrected" (and amplified up to 1.7x inside the plant window 5 - 22 cm), the pelvis offset followed = shaking legs in certain animations, on all models.
   (The old code also pinned a lifting foot to the ground at the start of every swing: ankle at 11.4 cm where the animation says 11.8 -> 17 cm, up to 4.5 cm too low.)
 * the calibrated heights themselves were learned from whatever idle animation was playing: your log shows foot height 0.106 -> 0.108 -> 0.114 -> 0.116 and toe height 0.005 -> -0.008 on one skin, and
   the right ankle frame calibration was thrown away 46 times (`rejUp R=46`), each time switching the ankle aim IK off and on again.

Fix (mm_footik.h): TerrainW() separates flat ground (surface within FlatBand = 6 mm of the plane the animation assumed, not tilted) from real terrain / objects (full from 26 mm up, blended between).
 * the planted-foot pull is multiplied by that weight: on flat ground the animation is not corrected towards the calibrated height, so the pelvis offset stays 0;
 * the hard floor tolerates FlatSlack = 4 cm of animation sink on flat ground (it is strict again as soon as a surface rises above the plane: steps, kerbs, bodies, boxes, slopes);
 * foot / toe heights and the ankle frame are learned only in an UPRIGHT stance (hip - ankle >= 0.78 of the leg; a crouch is ~0.6), and an odd pose can no longer throw an already learned ankle frame away.
[FootIK] FlatFix=0 = exactly v15.3.5 (verified bit-identical, 414 checkpoints).

main.cpp (all SDK-touching code is template / `requires` guarded like UsesColGet; compile-checked here only against mock SDK types, NOT built with the Plugin SDK):
 * the foot probe ignores things that are attached to the player (a mod's weapon / effect / carried object): it casts again below them (MmHitAttachedToPlayer, mmcarry::ChainReaches);
 * dead-body ground ignores peds that are hidden (m_bIsVisible = false);
 * new diagnostic: when BOTH ankles are held up by the hard floor by > 2.5 cm for 20 frames the log prints "footik: both feet are being held up by a surface ..." (lift, surface height over the root ground,
   dead body yes/no, flat-weight) plus up to 3 "footik: foot probe surface entity ..." lines (type 1 building / 2 vehicle / 3 ped / 4 object, model id, visible). If an object really is under the feet while
   the ground looks flat, send that part of the log: it names the entity. The F9 dump shows `flat-weight L/R` (0 = flat ground).

Verified here (SDK-free offline): new tools/test_footik_flat.cpp reproduces both symptoms on the v15.3.5 header (36 of 52 checks fail: calibration off by 1.4 cm moves the pose 14 mm and the pelvis 14 mm, a pressed
crouch lifts both ankles 45 mm, a trembling crouch makes the IK move ankles up to 24 mm and add 1.7 mm/frame of its own motion, hovering feet are moved up to 49 mm, a crouch charge poisons the learned foot
height, the ankle frame is dropped twice) and passes all 64 checks with the fix (also for 0.9x, 1.6x and 2.5x skeletons; a 10 cm box under both feet and a 3 cm kerb still hold the feet up; the diagnostic fires
for the box and stays silent on flat ground). test_footik (3729), test_footik_big (139), test_v15, test_v152, test_corpse, test_carry, test_animblock still pass. Terrain scenarios (stairs, slope, rolling
ground, downhill, cold start) produce identical ankle positions with FlatFix=1 and 0.
Not verified: nothing was run in GTA; the jump-charge animation itself is not in the logs (only that it plays as a non-looped "muscular" clip), so the reproduction uses a synthetic crouch / tremble / press-in pose.
Not changed: knee hinge calibration, lean / posture. If something still lifts both feet on flat ground, the new "held up by a surface" log line says what it is.
