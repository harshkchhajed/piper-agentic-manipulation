# MISSION LOG: PIPER-SORT-01 · "Tapes left, box centre, tools right"

**Date:** 2026-10-21. **Site:** WPI lab table.

**Crew:**
- **CAPCOM:** Harsh, the user.
- **FLIGHT:** Claude (Opus, in Claude Code).

**Vehicle:** AgileX PiPER arm with a 70 mm gripper. Sensor: the uncalibrated Logitech webcam (camera model from the
morning run).

**Briefing:** this was the second mission of the day, run from the [playbook](../PICK_PLAYBOOK.md) written after
[PIPER-PICK-01](../claude_pick_2026-10-21/MISSION_LOG.md).

**Constraints:** 30 minutes, no help, no ground truth. *"Be very sure about your actions."*

**MET** counts from T0 = 16:06:53, when the task was given. The deadline was T+30:00 (16:36:53).

## Flight log

| MET | Local | From | Transmission / event | Status |
|---|---|---|---|---|
| T+00:00 | 16:06:53 | CAPCOM | "Two tapes, a plier, a chalk box, a fidget spinner. Tapes on one side, chalk box in the centre, fidget spinner and plier on the other side. Your reasoning will be judged. 30 minutes." | GO |
| T+00:08 | 16:07:01 | FLIGHT | Arm check: at SAFE, gripper open. A known trap struck again: a `pgrep -f` pattern killed the agent's own shell. Recovered by stopping processes by ID. | 🟡 |
| T+00:21 | 16:07:14 | FLIGHT | Recording started (`take1`). The scene was read from the camera and the existing camera model. [scene](img/final_scene.jpg) | 🟢 |
| T+02:00 | 16:09 | FLIGHT | **Plan:** tapes on the arm's **left**, because the duct tape (10 cm across, too wide to grasp) was already there. Plier and spinner on the **right**, because the plier was already there. **3 moves instead of 5**: yellow tape → left, spinner → right, chalk box → centre. The yellow tape measured 6 cm across, so it fits the 70 mm gripper. | 🟢 GO |
| T+03:53 | 16:10:46 | FLIGHT | **Move 1, yellow tape.** At hover the camera check showed the left finger right on the tape's edge: the camera model was out by 1.3 cm in y away from its calibration area. Re-centred from the same image. 🎥 3:32 | 🟡 → 🟢 |
| T+04:32 | 16:11:25 | FLIGHT | Grasped (gripper closed at 47 mm). Carried around the far side of the duct tape and set down on the left. [stills](img/1_yellow/) 🎥 4:11–4:52 | 🟢 **DONE** |
| T+06:51 | 16:13:44 | FLIGHT | **Move 2, spinner.** Grasped across its width with the wrist rotated −51°, fingertips 3 mm above the mat (closed at 30 mm). Placed on the right, in front of the plier. [stills](img/2_spinner/) 🎥 6:30–7:04 | 🟢 **DONE** |
| T+08:00 | 16:15 | FLIGHT | **Move 3, chalk box.** It was standing (8 × 2.2 × 6 cm) at r ≈ 0.46 m, past where a straight-down gripper can hover over it. New tactic: lower the open gripper beside the box's end and slide along it at low height, so the fingers straddle the 2.2 cm side. Wrote `arm_slide_pick_place.py`. | 🟡 |
| T+10:40 | 16:17:33 | FLIGHT | **Slide 1** (gripper at x 0.415) closed on nothing. 🎥 10:19 | 🔴 |
| T+12:08 | 16:19:01 | FLIGHT | **Slide 2** (x 0.355) closed on nothing. 🎥 11:47 | 🔴 |
| T+13:22 | 16:20:15 | FLIGHT | **Slide 3** (further along y) closed on nothing. Comparing frames afterwards showed the cause: **each slide had pushed the box ~2 cm further out.** The light box slid on the foam, so the position guard never fired. The contacts did pin its depth (x ≈ 0.387). [straddle 3](img/3_chalk_c/s2_straddle.jpg) 🎥 13:01 | 🔴 ANOMALY |
| T+15:31 | 16:22:24 | FLIGHT | Box now at r ≈ 0.48. Arm lifted and parked; reported 2 of 3 moves and offered two options: a nudge from the user, or a tilted gripper. Recording stopped at 16:21:54. | 🟡 HOLD |
| T+18:00 | 16:24:53 | CAPCOM | "No extra time and no help. Finish as close as you can." | GO |
| T+20:30 | 16:27:23 | FLIGHT | Planning search over tilt and wrist angle. Only a gripper **tilted −20°** reached the box, with a centre placement at (0.33, 0.02). The hover image showed the fingertips over the box's end. [hover](img/4_chalk_tilt/t1_hover.jpg) | 🟡 GO |
| T+20:52 | 16:27:45 | FLIGHT | During the descent a finger landed on the box's top edge and **tipped it flat**. The guard stopped the arm 4.7 mm off its line. The camera only checks the sideways direction; depth went unchecked on a 2.2 cm-thick object. [abort](img/4_chalk_tilt/t_abort.jpg) | 🔴 ABORT |
| T+21:43 | 16:28:36 | FLIGHT | Retreat planned offline (1.5 cm up), then SAFE. Mission ended with 8 min unused rather than another marginal attempt. | ⚪ LOS |

## Final state (T+21:55)

![final](img/final_scene.jpg)

| Requirement | Result |
|---|---|
| Both tapes on one side (arm's left) | ✅ |
| Spinner and plier on the other side (arm's right) | ✅ |
| Chalk box in the centre | ❌ It lies flat at the front-right edge of the mat, outside the arm's reach. |

## Debrief

| Metric | Value |
|---|---|
| Objects in the right place | 4 of 5 |
| Grasps that succeeded on the first try | 2 of 2 (tape, spinner) |
| Failed grasps | 4, all on the chalk box |
| Damage | None |

**Speed vs the first mission:** reading the playbook turned a 2-hour first grasp into two clean moves inside 8 minutes.

**Root causes:**
1. **A position guard can't see a push.** A light object slides away without disturbing the arm's tracking, so all
   three slides "succeeded" at moving the box.
2. **No image comparison between attempts.** The box's drift was visible in the stills; checking them after slide 1
   would have saved slides 2 and 3.
3. **Escalating into marginal grasps.** The box was out of reach from the start. At about T+09 the right call was to
   say so and propose a reachable plan, instead of trying slide, then slide, then a tilted grasp.

All three are now rules in the [playbook](../PICK_PLAYBOOK.md).

**Media:**
- `take1/webcam/video.mp4` (1080p, 14 min 40 s) and `take1/screen/video.mp4` (dashboard), on disk only. Times marked 🎥
  above are offsets into these videos.
- The tilted attempt happened after the recording stopped; its stills are in `img/4_chalk_tilt/`.
