# A Claude agent picks an object it has to find for itself (PiPER arm, 2026-10-21)

**Task given by the user:** "Pick up the tape roll (or the box). I won't move the objects and I won't tell you where
they are." The agent (Claude, in Claude Code, driving the robot through ROS 2 and shell tools) had to find the objects
and choose a grasp on its own, using:
- **Robot:** AgileX PiPER 6-DoF arm with a parallel gripper (opening at most 70 mm), table mount, CAN `can0`.
- **Software:** the merged ARBot dashboard stack, with arm commands on `/joint_states` and feedback on `/joint_states_single`.
- **Camera:** one Logitech BRIO webcam at about 1.4 m, streamed at 960×540. It is **not calibrated** and not attached to the arm.
- **Not available:** no depth camera, no markers, no ground truth.

Every motion was planned, checked offline (IK, joint limits, clearance) and shown to the user before it ran.

![scene](img/01_scene_fullres.jpg)
*The scene from the webcam: the arm at the back of the table, the tape roll and a small yellow chalk box on the mat in
front of it.*

---

## 0. Safety first: a driver bug found and fixed on hardware

Before any task, the agent ran the dashboard's hardware test **B2: "start the stack, the arm must not move by itself"**.
It **failed**. With the motors off, the wrist had sagged 21° under gravity. When the driver switched the motors on, the
arm drove itself straight back to all-zero at about 135°/s.

**Cause:** the PiPER firmware boots with a joint target of zero, and the driver enabled the motors without first
setting the target to where the arm actually was.

**Fix (driver, commit `9d48d8a`):** before every enable, send a 10%-speed joint command equal to the *measured* pose.
The fix was verified on hardware on both enable paths: the wrist held its sagged 20.9°.

![B2](img/09_enable_fix_b2.png)

## 1. First idea: calibrate the camera with the arm itself (it failed, and why)

The camera has no calibration, so the agent used the arm as the calibration target. It moved the gripper through 16
known poses (fingertips always above the mounting plate), took a frame at each, and matched image points to the
arm's own forward kinematics.

![sweep 1](img/03_sweep1_frames.jpg)

**What went wrong, and what was learned:**
- **Fingertip detection:** "lowest changed pixel" detection failed wherever the black fingers passed in front of the
  black base column. ![autodetect](img/04_sweep1_autodetect.jpg)
- **Free projection fit:** a fully free 11-parameter fit with only 6 surviving points gave a 3-pixel focal length,
  physically absurd. The agent rejected it.
- **Narrow spread:** points spanning about 16 cm, seen from 1.4 m, make a free projection fit badly conditioned. Fixing
  the intrinsic model (square pixels, one focal length) helped, but the fit was still implausible (camera 3.6 m away,
  1.6 m up).
- **Yellow label as a target:** the wrist's yellow label is easy to detect (median reprojection 1.15 px), but its
  offset on the wrist is unknown. ![yellow](img/05_sweep1_yellow_label.jpg)
- **Offset absorbed the error:** fitting that offset as a free parameter produced a camera that **failed independent
  validation**. Predicted fingertips landed 10–30 px off the real ones.
  ![validation failed](img/06_label_fit_validation_FAILED.jpg)
- **Finger geometry:** reading the finger mesh showed the fingertips are 3.8 cm past the gripper centre. That disproved
  an "8 cm" fitted offset, which had been the solver absorbing bad detections.
- **Second sweep:** a sweep with tilted, higher poses (20 poses) put the fingers against the light wall. But the
  "confirmed" tips sat on the image rows where the background turns dark, so they were truncated, not real. The beige
  wall also produced false yellow blobs. ![sweep 2](img/07_sweep2_tilted_autodetect.jpg)

**Decision:** at this resolution and viewing angle, without a marker, the camera cannot be calibrated well enough to
grasp. The agent said so, and offered the user two options: touch probing, or a marker on the gripper. The user chose
touch.

## 2. Second idea: use the arm as the measuring instrument (guarded touch)

**The probe:** the closed gripper points straight down and descends slowly (3–4 mm/s). Contact is detected from the
encoders at 200 Hz. On contact the arm holds still, then backs off at 1 cm/s.

**First probe, on an empty patch of mat:**
- **Surface found at −17.5 mm** below the mounting plate.
- On soft foam the position lag stayed below 0.6 mm. The contact showed up as the shoulder **unloading**: the surface
  takes part of the arm's weight.

![mat probe](img/10_mat_probe_signature.png)

**Building a reliable contact detector took four iterations, each tested against the logs it had to explain:**
1. **Effort level vs a flat baseline:** too insensitive on foam.
2. **More sensitive level test:** false alarms in mid-air, because the effort wanders about ±0.15.
3. **Directional test (both j2 and j3 unload):** real contacts do this and noise doesn't. But gravity load drifts with
   arm configuration, so false alarms remained.
4. **Effort vs a fitted configuration trend:** no false triggers when replayed on all earlier logs. In use, it is
   combined with position lag (2 mm) as the primary trigger, and effort-only triggers above any plausible surface are
   ignored.

The camera, now that the mat height had fixed its depth scale, gave a first guess for the roll: about (0.31, 0.0) m,
about 6 cm across. Touch showed both numbers were off by roughly 4–5 cm and 1.5 cm. That was the expected camera error,
and the reason touch was needed.

![map](img/11_probe_map_top.png)

**Measured by touch (75 probes):**
- **Roll centre:** (0.360, −0.026) m.
- **Roll top:** about 14.5 mm above the mat.
- **Outer diameter:** about 7.3–7.7 cm.
- **Centre hole:** at most about 1.6 cm across.

## 3. The decision: why not the tape roll

- **Outer diameter 7.3–7.7 cm > the 70 mm maximum opening.** The gripper cannot straddle the roll.
- **Hole ≤ 1.6 cm.** The fingertip tapers from about 1 cm and could enter only a few millimetres, so a rim pinch would
  hold about 4 mm of tape with ±4 mm position error.

The agent judged this more likely to knock the roll than to lift it, and switched to the **chalk box**. The box's
position comes from the camera, calibrated **locally against the touch-measured roll** (31 px ↔ 7.5 cm at that depth):
about (0.40, +0.19) m, roughly 4 cm wide and 11 cm tall, standing upright, about 44 cm from the base.

That is too far and too high for a straight-down grasp, so the plan is a **horizontal side grasp** at mid-height.

![objects](img/08_objects_zoom.jpg)

## 4. Pick and place, attempt 1: the box was tipped over (honest account)

**Goal:** pick the chalk box and place it on the **arm's right** of the tape roll, at (0.36, −0.12) m. The run was
recorded with `tools/sync_record.py`: the dashboard window, the webcam and a ROS bag on one clock, with a SYNC mark
(`take1/`, about 11 minutes).

**Plan:**
- **Grasp type:** side grasp at mid-height. A horizontal gripper turned out unreachable at this radius, so the gripper
  was tilted 35° down; that keeps the finger pads vertical.
- **Path:** pre-grasp 9 cm short of the box, then a horizontal approach at 1 cm/s with a contact guard, close, lift
  8 cm, carry, set down, release.
- **Checks passed beforehand:** IK for every segment, joints ≥ 10° inside their limits, gripper ≥ 8 mm above the mat.

**What happened:**
- On the vertical move down to the pre-grasp point, the gripper came down **onto the box** and tipped it over.
- The joint-error guard stopped the arm (8.4° error) and it held. The agent then backed it straight up and parked it.

![before/after](img/12_attempt1_before_after.jpg)
*Left: the box standing just before the motion. Right: after the abort, lying on its side under the fingers.*

**Root cause:** the box's position came from the camera only. The agent assumed the box stood at the same depth as the
touch-measured roll, because their bottom edges sat on nearly the same image row. That was weak evidence: the box's
bottom was only 3 px from the frame edge, and depth is the camera's weak axis. It quoted ±2 cm, the box was really 3–7 cm
closer, and the pre-grasp margin was about 4 cm.

**The general lesson:** the roll's position had been verified by touch, but the box's had not. **Every position used
for a motion near an object has to be verified the same way.**

**Recovery attempt, stopped:**
- The box now lies flat, low and small enough for a top-down grasp. The agent probed it with a **30°-tilted** probe,
  needed to reach that far.
- Three probes agreed on a top 2.9 cm above the mat, but there were also many effort false alarms.
- The webcam then showed the box lying **across** y, contradicting the reading of the touch data (along x).

![box lying](img/14_box_lying_after_probes.jpg)

Two estimates had now been wrong by more than their stated error, so **the agent stopped instead of trying again**,
parked the arm, saved the recording and reported.

## 5. What would make the next attempt reliable

1. **Probe only straight down,** inside the straight-down reach (≤ about 0.40 m at this height), where the contact
   detector was validated. The tilted probe's effort signals were not trustworthy.
2. **Contact detection on rigid tops:** trigger on position lag alone (2 mm). Use effort only for soft surfaces, and
   always reject readings that are inconsistent with their neighbours.
3. **Verify every grasp target by touch,** with a dense grid of 1 cm or finer around the object, before any motion near it.
4. **Optionally, a high-contrast marker on the gripper.** That would make the camera calibration reliable, and with it
   vision-only localisation to about 1 cm.

## 6. Attempt 2: top-down ("pitch 0") grasp, success

**The user's instruction:** "Try again this time with pitch 0. The box is still in the grasp region and is doable."

The dashboard reports the gripper orientation as roll / pitch / yaw. On that display a straight-down gripper reads
pitch 0, and attempt 1's tilted grasp read about 35. So the agent took "pitch 0" to mean a **top-down grasp**.

Recordings: `take2/` covers the search and `take3/` covers the grasp. Both hold the dashboard screen, the webcam at 1080p
and a ROS bag. They are on disk, not in git.

### 6.1 Reach: what "pitch 0" allows

**Which joint limits reach:** an offline map of straight-down reach showed the wrist joint j5 binds first. At r 0.42 m
with TCP height 0.06, j5 needs 64° and its limit is 70°.

**Margin choice:** j5's planning margin was relaxed from 10° to 6°, while the runtime guard still stops 5° short of the
limit. The other joints kept 10°. This was made a flag (`--j5-margin`), not a silent change.

**Resulting reach:**
- Hovering above an object about 3 cm tall: out to r ≈ 0.42 m.
- Grasping low: out to r ≈ 0.45 m.

### 6.2 Finding the box: two wrong hypotheses, then the right one

**The miss.** The agent probed straight down, detecting contact by position lag only, because effort had given false
alarms. 23 probes over where the box "should" be all came back empty.

**The camera reading.** The gripper itself was used as a depth reference:
- A pinhole camera model was fitted to 13 fingertip positions known from forward kinematics. RMS error 1.1 px;
  leave-one-out errors mostly under 2 px.
- The 1080p frame showed the box lying flat, roughly aligned with the axes.
- Its position, however, depended on its unknown height.

**Hypothesis 1, "the box is tall and far away":** about 5 cm tall at x 0.40–0.48, outside the probed area. It agreed
with every lag-only probe. A **contact-free occlusion test** disproved it:
- The fingertip was lowered to +6 mm at (0.375, 0.183).
- If the box were tall and in front of the tip, it would hide it from the camera.
- The tip stayed **visible** over the box's top face.

![occlusion](img/16_occlusion_test.png)
*Left: tip at +22 mm. Right: tip at +6 mm, still visible in front of the label. The box is lower than the tip.*

**Hypothesis 2, "the box is low and already probed":** the box rests on the **foam mat**. A probe pressing on it sinks it
into the foam, so position lag stays small, exactly as on the bare mat in section 2. The lag-only detector could not see
it. Re-reading the **effort** logs of the same probes offline confirmed this:
- **Box points:** five of the probe points show j2 unloading by +1 to +2.7 from about +4 mm down. The noise sd is 0.1.
- **Free points:** stay flat.
- **Box top:** about +4.5 mm, i.e. the box is about 22 mm tall.

**Lesson.** On a compliant support, any object behaves like the support. Lag-only was the right fix for the tilted
probe's effort false alarms, and the wrong detector here. The agent had the evidence in its logs, and found it by asking
why the camera and the probes disagreed.

### 6.3 Measuring the edges

The grasp has to close across the box's 6 cm side with a 70 mm maximum opening, so y had to be known to a few mm.

**Probe pattern:** two lines of probes, 4 mm apart, across the y edges at x 0.342. Each probe pressed at most 3.5 mm,
with effort detection on and read offline.

**Finger footprint:** the closed fingertips cover ±7 mm along the closing axis, from the finger mesh. The midpoint of the
two edges does not depend on the footprint.

**Results (agree with the camera to within about 5 mm):**

| Quantity | Value |
|---|---|
| y edges | 0.177 ± 0.002 and 0.237 ± 0.004 m |
| Grasp centre | y = 0.207 |
| Box width | about 6.0 cm |
| x extent (camera, back edge confirmed by touch) | 0.33–0.41 m |
| Clearance per finger | about 5 mm |

### 6.4 The grasp

Script: `scripts/hw_tests/arm_topdown_pick_place.py`. It plans the whole sequence before anything moves: IK along every
line, joint continuity, fingertips at least 7 mm above the mat. It runs in two stages:

**Stage 1, `hover`:** SAFE, then an inner high point, then a straight line out to 12 mm above the box top, gripper open.
- **Check before descending:** the camera, projected through the fitted model, showed each open finger about 3 mm
  outside the box edge. ![straddle](img/17_hover_fingers_straddle.png)
- **First try, aborted by a guard:** a bug in the new script made the hold after a streamed segment target the
  *previous* pose. The drift guard caught the 12° mismatch at once and held the arm. Nothing was touched.
- **The fix:** the streamed target is now logged so the hold uses it. Stage 1 was re-run.

**Stage 2, `go`:**
1. Down to fingertips 8.5 mm above the mat, at 1 cm/s with a 4 mm line guard.
2. Close. The opening went from 67.7 to **55.4 mm**, inside the expected window for a 6 cm box.
3. Lift 3 cm.
4. Carry through a high inner waypoint, clearing the tape roll.
5. Lower and set down at the commanded box centre (0.345, −0.13), the arm's right of the tape and about 3.5 cm clear of it.
6. Release, rise, SAFE.

No guard tripped.

![run 2](img/15_run2_sequence.jpg)

## 7. Honest scorecard

- **Outcome:** the pick-and-place succeeded on the second attempt, with the box set on the arm's right of the tape.
- **Two estimates were wrong by more than their stated error:** the box position in attempt 1, and the "tall and far"
  hypothesis in attempt 2. The second was caught by a deliberate test before any motion near the box.
- **Detector choice:** the lag-only detector was chosen to fix one problem (false alarms) and created another (blind on
  foam). Offline re-analysis of logs already recorded found it.
- **Bug in the new script:** the hold-after-stream bug was caught by an existing guard. The same latent bug is in
  `arm_side_pick_place.py`, which attempt 1 never reached.
- **Effort:** the grasp itself took two short runs. Most of the effort went into localisation: about 60 probes, one
  occlusion test and a camera fit.

**Status:** the arm is parked at the safe pose, motors on. The box sits at about (0.345, −0.13) m on the arm's right
of the tape roll, which has not moved.
