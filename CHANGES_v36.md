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
