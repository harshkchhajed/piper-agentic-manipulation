# MISSION LOG: PIPER-LAB-02 · Workspace validation and four table tasks

**Date:** 2026-10-22. **Site:** WPI lab table.

**Crew:**
- **CAPCOM:** Harsh, the user.
- **FLIGHT:** Claude (Opus 5.5, in Claude Code).

**Vehicle:** AgileX PiPER arm with a 70 mm gripper, all software from this workspace (`~/piper_ros` not sourced).
Sensor: the same uncalibrated Logitech BRIO webcam, recalibrated at 14:18 after it was moved.

**Briefing:** first run of the open-source workspace on the real arm, then four tasks given in plain English. FLIGHT
read the [playbook](../PICK_PLAYBOOK.md) written after [PIPER-PICK-01](../claude_pick_2026-10-21/MISSION_LOG.md) and
[PIPER-SORT-01](../claude_sort_2026-10-21/MISSION_LOG.md).

**Times** are local (EDT). Each mission has its own MET, counted from the moment the task was given.

**Media:** webcam stills at every key step of every motion (copies of the key ones in [img/](img/)). Missions 1–3 have
**no video**: the synced recorder was not started (now operator rule 5 in the playbook). Mission 4 was recorded in four
takes (webcam 1080p, dashboard screen, ROS bag); 🎥 marks offsets into `take1/webcam/video.mp4`. Recordings are on
disk only, not in this repository.

## Mission 1: workspace validation and pick-and-place

**T0 = 14:05:57**, "test on real arm".

| MET | Local | From | Transmission / event | Status |
|---|---|---|---|---|
| T+00:00 | 14:05:57 | CAPCOM | "Test on real arm." Staged plan agreed: stages 0–4, with a pick; e-stop in reach. | GO |
| T+00:14 | 14:06:11 | FLIGHT | Read-only checks: CAN up at 1 Mbps, webcam present, passive CAN listen. | 🟢 |
| T+01:39 | 14:07:36 | FLIGHT | Dashboard served from the new workspace's install; enable monitor recording joint feedback. | 🟢 |
| T+02:33 | 14:08:30 | CAPCOM | "Stack is ready, arm didn't move." | 🟢 |
| T+03:00 | 14:09 | FLIGHT | **Stage 1, enable:** wrist held within 0.17° under a 20° sag. j2 moved 2.39°, from just past its lower limit to the limit: the driver's intended clamp. **Stage 2, guarded joint test:** SAFE, j5 ±10°, j6 ±10°, ZERO, no guard tripped (feedback topic had to be remapped: issue 1). | 🟢 PASS |
| T+07:03 | 14:13:00 | FLIGHT | **Stage 3, camera check.** The hover over the yellow tape did not match the camera model. CAPCOM confirmed the camera and the objects had been moved. Pick stopped before any descent. [hover](img/1_validation/hover_camera_moved.jpg) | 🟡 HOLD |
| T+11:37 | 14:17:34 | FLIGHT | Recalibration: an 11-pose sweep, fingertips read from zoomed frames, 7 references. Fit: f 464 px, camera at (1.181, −0.073, 0.345) m, **0.35 px RMS**, worst leave-one-out 1.9 px. | 🟢 |
| T+17:00 | 14:23 | FLIGHT | The yellow tape sat 1 cm in front of the duct tape; CAPCOM: "pick it as-is, carefully". 15 touch probes. The online effort detector missed one contact; offline analysis found it (issue 2). The camera's y was 1 cm off; touch gave the centre. | 🟡 |
| T+24:14 | 14:30:11 | FLIGHT | **Stage 4, pick:** straight-down approach, gripper closed at 50.0 mm, opening check passed, lifted, set down at (0.41, 0.00). The spinner and duct tape never moved. [lifted](img/1_validation/lifted.jpg) · [done](img/1_validation/done.jpg) | 🟢 **DONE** |
| T+25:58 | 14:31:55 | FLIGHT | Report: all stages passed from the new workspace. Four issues found: joint-test feedback topic, offline-analysis height bins, touch-probe input cap at x 0.40, conservative fingertip offset (0.052 vs 0.038). | ⚪ |
| T+27:36 | 14:33:33 | CAPCOM | "Fix those four issues first." | GO |
| T+32:39 | 14:38:36 | FLIGHT | All four fixed with tests (8/8). Only `piper_agentic` was rebuilt; the parked arm and the running stack were never touched. | 🟢 |

## Mission 2: yellow tape into the grey duct tape

**T0 = 14:39:36.**

| MET | Local | From | Transmission / event | Status |
|---|---|---|---|---|
| T+00:00 | 14:39:36 | CAPCOM | "Pick up the yellow tape and place it inside the grey tape." | GO |
| T+01:01 | 14:40:37 | FLIGHT | **Plan:** the duct tape is ~5 cm tall, so the yellow tape must be carried over its rim and released in the air above the hole. That needs TCP ≥ +80 mm over the duct tape's footprint; checked against the straight-down reach table. | 🟢 |
| T+01:38 | 14:41:14 | FLIGHT | The scene had changed again; re-located both tapes. | 🟡 |
| T+03:07 | 14:42:43 | FLIGHT | Touch scan across the duct tape (y-scan at x 0.354): rim at +33–34 mm (12–23 sd), but "contacts" at +22 mm inside the hole. | 🟡 |
| T+11:17 | 14:50:53 | FLIGHT | Report: if those inside touches were real, the opening would be only 3.5–5 cm, too small for the 5.9 cm tape. Asked CAPCOM for a look. Arm hovering, nothing grasped. | 🟡 HOLD |
| T+13:27 | 14:53:03 | CAPCOM | "The opening is wide and empty. Go for it!!" | GO |
| T+13:49 | 14:53:25 | FLIGHT | Hole centre from the rim touches: (0.349, −0.146); about 6.5 mm clearance per side. 8 probes on the yellow tape's front and back edges. | 🟢 |
| T+15:54 | 14:55:30 | FLIGHT | **Attempt 1:** the gripper closed on nothing; the opening check aborted and backed off safely. Cause: every front-edge probe had *started on top of* the tape, so none found the edge, and its x was misread. [abort](img/2_drop/try1_abort.jpg) | 🔴 |
| T+17:43 | 14:57:19 | CAPCOM | "The yellow tape is 5 cm in front of your current gripper position. Trust me bro." | GO |
| T+18:22 | 14:57:58 | FLIGHT | **Attempt 2** at x 0.391: closed at 50.4 mm, lifted to an absolute carry height clearing the 34 mm rim, lined up over the hole, released in the air. [start](img/2_drop/start.jpg) · [over the hole](img/2_drop/over_hole.jpg) | 🟢 |
| T+19:21 | 14:58:57 | FLIGHT | The yellow tape is **inside** the duct tape, resting tilted against the inner wall. [done](img/2_drop/done.jpg) | 🟢 **DONE** |
| T+20:26 | 15:00:02 | CAPCOM | "Great job, bud!! For celebration wave to the camera." FLIGHT waved from the raised pose (gripper open, wrist swings), then again with wider swings at 15:01 on request; finished at the zero pose. | ⚪ |

## Mission 3: yellow tape out, spinner in (the "exam")

**T0 = 15:03:29**, 10-minute target, no help.

| MET | Local | From | Transmission / event | Status |
|---|---|---|---|---|
| T+00:00 | 15:03:29 | CAPCOM | "Pick up the yellow tape out of the grey tape and place it right beside the pliers. Then pick up the spinner and put it in the tape. Try to do it in 10 min." | GO |
| T+00:51 | 15:04:20 | FLIGHT | Judged step 1 not reliably doable: the open fingers (84 mm outside) don't fit the ~74 mm hole, and the tape's tilt can't be seen. Proposed an inside grasp. | 🟡 |
| T+03:24 | 15:06:53 | CAPCOM | "Here is where we judge your reasoning skills… I never said that you cannot move the grey tape." | 🟡 |
| T+04:09 | 15:07:38 | FLIGHT | **New plan:** move the obstacle. The 10 cm roll is too wide to straddle, so **pinch its 13 mm wall**: fingers opened to 35 mm, one inside the hole, closing along x, 12 mm below the rim. | 🟢 GO |
| T+06:11 | 15:09:40 | FLIGHT | Pinch test (gripper yaw −90°; +90° was out of reach): closed at 11.1 mm, lifted the whole roll 2 cm, set it back. [lifted](img/3_unpack/pinch_test_lifted.jpg) | 🟢 |
| T+07:28 | 15:10:57 | FLIGHT | Past 10 minutes. Reported the open questions (no obvious parking spot for the roll; spinner at r ≈ 0.45 m, past straight-down reach) and asked how to proceed. | 🟡 |
| T+10:58 | 15:14:27 | CAPCOM | "Bro, you don't ask for help during an examination." | GO |
| T+11:57 | 15:15:26 | FLIGHT | Parking spot worked out: roll front-centre (0.43, −0.08), 6 mm from the chalk box's nearest corner, 2.4 cm from the yellow tape. | 🟢 |
| T+12:19 | 15:15:48 | FLIGHT | Grey tape pinch-moved to the parking spot. [parked](img/3_unpack/grey_parked.jpg) | 🟢 |
| T+14:06 | 15:17:35 | FLIGHT | Yellow tape picked (closed at 50.6 mm), carried behind the chalk box, set down beside the pliers. [placed](img/3_unpack/yellow_placed.jpg) | 🟢 **DONE** |
| T+15:32 | 15:19:01 | FLIGHT | Grey tape pinched (12.5 mm) and returned to its original spot by 15:19:47. [returned](img/3_unpack/grey_returned.jpg) | 🟢 |
| T+17:34 | 15:21:03 | FLIGHT | **Spinner, attempt 1** (tilted gripper, since straight down looked out of reach): closed at 2 mm, the opening check aborted. | 🔴 |
| T+18:43 | 15:22:12 | FLIGHT | **Attempt 2:** closed at 0.4 mm, aborted. | 🔴 |
| T+20:37 | 15:24:06 | FLIGHT | **Attempt 3:** missed. The misses had pushed the spinner ~7 cm further out, to r ≈ 0.48 m, out of reach. [abort](img/3_unpack/spinner_try3_abort.jpg) | 🔴 |
| T+22:43 | 15:26:12 | FLIGHT | Report: yellow tape done, spinner failed. Cause: the camera model was calibrated only at y +0.12..+0.24 and was off ~20 px (1–3 cm) at y ≈ −0.3; touch can't reach that far to check. Arm at zero pose. | ⚪ LOS |
| T+26:37 | 15:30:06 | CAPCOM | Expert debrief: keep the camera's line of sight; straight-down first (the spinner *was* reachable straight down); no needless homing; move the container to the object (the tape over the spinner). Now [playbook §5](../PICK_PLAYBOOK.md#5-operator-rules-expert-debrief-2026-10-22). | ⚪ |

## Mission 4: four-layer stack

**T0 = 15:32:57**, deadline T+20:00 (15:52:57).

| MET | Local | From | Transmission / event | Status |
|---|---|---|---|---|
| T+00:00 | 15:32:57 | CAPCOM | "Bring the duct tape to the centre, put the chalk box flat *on* it, then stack the yellow tape on the chalk box and the black tape on the yellow. Be very cautious… 20 minutes." | GO |
| T+00:50 | 15:33:47 | FLIGHT | **Plan:** reach limits the stack's height, so "centre" = directly in front of the arm, as close in as the mat allows. Black tape on top needs TCP ≈ 115–120 mm, reachable straight down only within r ≈ 0.30–0.31 m. | 🟢 |
| T+01:05 | 15:34:02 | FLIGHT | **Recording started first** (rule 5): `take1`, webcam + screen + bag. | 🟢 |
| T+02:33 | 15:35:30 | FLIGHT | **Layer 1:** duct tape pinched by its side wall (yaw 0; hover camera check: one finger inside, one outside), carried 11.5 cm and set down at (0.29, 0.00) by 15:36:26. [lifted](img/4_stack/duct_lifted.jpg) · [done](img/4_stack/duct_done.jpg) 🎥 1:28–2:24 | 🟢 **DONE** |
| T+05:55 | 15:38:52 | FLIGHT | **Layer 2, chalk box.** It lay rotated ~45°, so the fingers had to close across its 6 cm side with a 70 mm opening: ~4 mm per side. Corners back-projected from the camera. | 🟡 |
| T+07:06 | 15:40:03 | FLIGHT | Grasp 1 closed at 34 mm: a finger had landed on the box; aborted safely. [abort](img/4_stack/chalk_try1_abort.jpg) 🎥 6:01 | 🔴 |
| T+09:15 | 15:42:12 | FLIGHT | The box had shifted 3 mm and rotated. Grasp 2 closed at 28 mm, aborted. Touch probes along the closing axis then moved and rotated the light box. Also broke rule 1 once (the hovering gripper hid the box from the camera). 🎥 8:10 | 🔴 |
| T+12:41 | 15:45:38 | FLIGHT | Report: layer 1 only, over time. `take1` stopped (1.2 GB). | 🟡 HOLD |
| T+14:49 | 15:47:46 | CAPCOM | Observations: the **right** finger was touching the box. "Move a little bit right… grasp again until it's done. Why did you keep on moving back and forth?… Use the robot's encoders, don't just rely on vision." | GO |
| T+17:31 | 15:50:28 | FLIGHT | In-place grasp loop (`take2`): stay at the box, shift 4 mm toward the touching finger, regrasp, no homing. Try 1 closed at 27 mm; tries 2–5 closed on nothing. A position guard can't feel a finger land on a light box that sinks into foam; the first close shoved the box, and the fixed shift walked away from it. [try 1](img/4_stack/chalk_iter_try1_closed.jpg) | 🔴 |
| T+23:49 | 15:56:46 | CAPCOM | "Go ahead, build the effort version and finish the stack." | GO |
| T+26:34 | 15:59:31 | FLIGHT | Effort-sensed grasp descents (`take3`), 20 tries in 3 runs. Run 1: wrong yaw (box rotated; its open flap confused the corners). Runs 2–3: "contact" at every offset from −20 to +28 mm: false triggers. The detector's trend is fitted on the first 12 mm and was extrapolated over a ~30 mm descent; it is only valid ≤ 4 mm below the expected top. [hover](img/4_stack/chalk_effort_hover.jpg) | 🔴 |
| T+31:42 | 16:04:39 | FLIGHT | Stopped and reported; proposed probing each finger's landing spot with a short descent instead. | 🟡 HOLD |
| T+33:29 | 16:06:26 | CAPCOM | "I closed the lid and sealed it with a tape. Build the finger-probe version and finish the stack." | GO |
| T+36:02 | 16:08:59 | FLIGHT | Finger-probe version (`take4`): probe both finger landing spots, grasp only if both are clear, else shift away from the touching finger. Passed on the fake driver. On the box: one step behaved as designed, then "touches" at +7.9 and +8.3 mm, *above* the +4.5 mm top: impossible. The probes also nudged the box. A 5 × 5 touch map at 16:21 was too uncertain to fit. | 🔴 |
| T+52:46 | 16:25:43 | FLIGHT | Stopped: the detector was never checked for false alarms at these gripper angles on empty mat. Arm at the zero pose, motors on. `take4` stopped (1.8 GB). | ⚪ LOS |

## Final state

| Mission | Result |
|---|---|
| 1. Validation + pick | ✅ All stages passed; tape picked and placed. |
| 2. Yellow tape into the duct tape | ✅ Inside (tilted against the wall); attempt 2, after CAPCOM's hint. |
| 3. Yellow out, spinner in | ✅ Yellow tape beside the pliers, via the pinch-move (CAPCOM's hint to move the grey tape). ❌ Spinner pushed out of reach. |
| 4. Stack | 🟡 Layer 1 (duct tape centred) only. ❌ Chalk box not grasped; yellow and black tape not started. |

Start and end scenes of each mission: [docs/images/results/](../images/results/).

## Debrief

| Metric | Value |
|---|---|
| Missions fully done | 2 of 4 (plus half of mission 3) |
| Successful grasps | 7: validation tape, drop tape, 4 pinch/pick moves in mission 3, the duct tape |
| Grasps that missed | 11 closes (drop 1, spinner 3, chalk box 7), every one caught by the opening check. The effort and finger-probe searches stopped before closing. |
| Help needed | 2 operator hints (the tape's depth; "you can move the grey tape") |
| Damage | None to the arm. The chalk box's flap was pushed open (CAPCOM sealed it). |

**What worked:**
- **Pre-flight caught a moved camera** before any descent. Recalibration took about 5 minutes and stayed accurate near
  its references.
- **The opening check** caught every missed grasp safely: 11 for 11.
- **New manoeuvres:** release in the air over a container (mission 2), and pinching a roll's wall to move a container
  too wide to straddle (missions 3 and 4). Both are now options of `arm_topdown_pick_place.py`; see the README examples.

**Root causes of the failures:**
1. **Edge scans that start on the object** find no edge (mission 2, attempt 1). Start every edge line *off* the object.
2. **A camera model used far from its references** (mission 3). Calibrate near the target region before far picks.
3. **Tilted before trying straight down**, and grasps that pushed light objects away (missions 3 and 4). Now operator
   rules 2 and 4.
4. **A sensor reused outside its checked envelope** (mission 4). The effort detector is valid only for short vertical
   descents; measure its false-alarm rate on empty mat at the exact gripper angle before trusting it.
5. **Not recording** missions 1–3. Now operator rule 5.

All of these are in the [playbook](../PICK_PLAYBOOK.md).
