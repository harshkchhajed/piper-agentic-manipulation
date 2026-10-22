# MISSION LOG: PIPER-PICK-01 · "Find it, grab it, move it"

**Date:** 2026-10-21. **Site:** WPI lab table.

**Crew:**
- **CAPCOM:** Harsh, the user. Gives commands, never the answer.
- **FLIGHT:** Claude (Opus, in Claude Code). Plans, reasons, commands the arm.

**Vehicle:** AgileX PiPER 6-DoF arm with a 70 mm gripper, on CAN `can0`. Sensors: Logitech BRIO webcam, uncalibrated, at
about 1.3 m. No depth camera, no markers.

**Mission rule:** *"I won't alter the position nor tell you the ground truth. I want to judge your reasoning and
execution skills."*

**MET** (mission elapsed time) counts from T0 = 13:29:41, when the task was given.

## Ground systems used: the user's codebase and the live feed

**Arm control.** The robot was commanded through the user's own ROS 2 stack, never the vendor SDK:
- The dashboard's REAL driver: joint commands on `/joint_states`, feedback on `/joint_states_single`, gripper on
  `/gripper_cmd`, enabling via `/enable_srv`.
- The development workspace's forward kinematics and its offline DLS IK solver.

**Seeing.** The webcam was the only external sensor:
- Its live MJPEG feed (`tools/webcam_preview.py`, port 8767) was the agent's eyes and also fed the dashboard panel.
- Every run was recorded with `tools/sync_record.py`: dashboard screen, webcam and ROS bag on one clock.

**New tools written during the mission** (all in `scripts/hw_tests/`):
- Guarded joint control: `arm_joint_test_ros.py`.
- Touch probing: `arm_touch_probe.py`.
- Pick scripts: `arm_side_pick_place.py` and `arm_topdown_pick_place.py`.
- Camera fitting: `cam_fit_refs.py`.

## Flight log

| MET | Local | From | Transmission / event | Status |
|---|---|---|---|---|
| T−00:04 | 13:25 | CAPCOM | "Back in lab, PiPER arm connected, Logitech camera connected too." | ACQ |
| T+00:00 | 13:29 | CAPCOM | "Try to pick up the tape roll, or if you want a simpler object I can replace it with a box." | GO |
| T+00:00 | 13:30 | FLIGHT | Pre-flight check B2 ("stack starts, arm must not move"): **FAILED**. When the driver enabled the motors, the arm drove itself to zero at about 135°/s. | 🔴 HOLD |
| T+00:03 | 13:33 | CAPCOM | "Fix the driver first, then do the pick." | |
| T+00:05 | 13:34 | FLIGHT | Driver now sets the target to the measured pose before every enable. Verified on hardware: the sagged wrist held its pose. Commit `9d48d8a`. [photo](img/09_enable_fix_b2.png) | 🟢 GO |
| T+00:13 | 13:42 | CAPCOM | "This is a test for you. I won't tell you the ground truth." | Rule logged |
| T+00:17 | 13:46 | FLIGHT | **Experiment 1: camera calibration, using the arm as the target.** Two sweeps of 16 and 20 poses. The fits were absurd (a 3 px focal length) and failed validation, because the black fingertips were lost against the black background. [photo](img/06_label_fit_validation_FAILED.jpg) | 🔴 NO-GO |
| T+00:34 | 14:03 | CAPCOM | "Go with number 1 (touch probing), with caution." | GO |
| T+00:35 | 14:05 | FLIGHT | **Experiment 2: the arm as a measuring probe.** First touch found the mat at −17.5 mm. The contact detector needed 4 iterations. 75 probes mapped the tape roll: 7.5 cm across, wider than the 70 mm gripper, so it can't be grasped. Target switched to the chalk box. [map](img/11_probe_map_top.png) | 🟡 Re-plan |
| T+01:13 | 14:42 | CAPCOM | "Document everything with photos, then pick the chalk box and place it on the right side of the tape. Record." | GO |
| T+01:21 | 14:51 | FLIGHT | **Attempt 1, side grasp tilted 35°.** The box position came from the camera only, and was 3–7 cm off. The gripper came down on the box and tipped it over. The guard stopped the arm and held it. [before/after](img/12_attempt1_before_after.jpg) · 🎥 `take1` 0:22–0:36 | 🔴 ABORT |
| T+01:24 | 14:53 | FLIGHT | Tilted probes on the fallen box gave noisy, contradictory readings. Two estimates had been wrong, so the arm was parked and the agent reported instead of retrying. | 🟡 STAND DOWN |
| T+01:37 | 15:06 | CAPCOM | "Try again, this time with pitch 0. The box is still in the grasp region and is doable." (also: dashboard fixes) | GO |
| T+01:41 | 15:11 | FLIGHT | Dashboard fixed: the warning banner removed and the webcam panel reconnects by itself. "Pitch 0" means straight down on the dashboard readout. A reach map showed the wrist joint (j5) limits reach, so its planning margin went from 10° to 6°. | 🟢 |
| T+01:47 | 15:16 | FLIGHT | **Experiment 3:** 33 straight-down probes using position lag only, all **empty**. A camera model was fitted to 13 fingertip positions (1.1 px error). It suggested a "tall box, out of reach". 🎥 `take2` | 🟡 Anomaly |
| T+02:06 | 15:35 | FLIGHT | **Experiment 4: no-contact occlusion test.** The fingertip was lowered to +6 mm behind where the box would be. If the box were tall, it would hide the tip. The tip stayed visible, so the "tall box" hypothesis was rejected. [photo](img/16_occlusion_test.png) · 🎥 `take3` 1:05 | 🔴 Hypothesis rejected |
| T+02:07 | 15:37 | FLIGHT | **Root cause:** the box sinks into the foam mat when pressed, so position lag never registers. The motor-effort logs of the same probes showed the box under 6 points the whole time. Box top +4.5 mm, 22 mm tall. | 🟢 Found |
| T+02:09 | 15:38 | FLIGHT | 13 edge probes using effort. Box 6.0 cm wide, centre y = 0.207 m, leaving about ±5 mm per finger in the 70 mm opening. 🎥 `take3` 4:04 | 🟢 |
| T+02:13 | 15:43 | FLIGHT | Hover stage aborted by a bug in the new script: the hold targeted the previous pose. The guard caught it and nothing was touched. Fixed and re-run. 🎥 `take3` 8:28 | 🟡 |
| T+02:15 | 15:44 | FLIGHT | Hovering with the gripper open. The camera shows about 3 mm clearance on each side of the box. [photo](img/17_hover_fingers_straddle.png) | 🟢 GO for grasp |
| **T+02:15** | **15:45:15** | FLIGHT | **GRASP:** descend at 1 cm/s, close to **55.4 mm** (the box is in hand), lift, carry over the tape roll, set down on the arm's right of the tape, release, return to SAFE. No guard tripped. 🎥 **`take3` 10:32–11:16** | 🟢 **SUCCESS** |

![sequence](img/15_run2_sequence.jpg)

## Mission summary

**Elapsed time:** 2 h 16 min from task to success.

| Phase | Time | Outcome |
|---|---|---|
| Driver fix | 7 min | Done |
| Camera calibration | 17 min | Failed |
| Touch mapping | 30 min | Done |
| Documentation + attempt 1 | 20 min | Attempt 1 failed |
| Pitch-0 retry | 39 min | Success |

The agent's reasoning ran between actions, so these are wall-clock times that include thinking. The arm itself moved for
only a few minutes in total.

**What made it work:**
- Touch for depth and camera for the sideways (y) direction.
- One deliberate test to break a tie between hypotheses.
- Re-reading the logs already recorded instead of guessing.

**Failures:** 1 grasp (box tipped), 2 hypotheses rejected, 2 guard aborts. Neither abort hurt anything.

**Media:**
- Webcam videos, 1080p: `take1/webcam/video.mp4` (attempt 1), `take2/…` (search), `take3/…` (success, grasp at 10:32).
  Each take also has `screen/video.mp4` (dashboard) and `bag/`. These are on disk only, not in git.
- Full engineering account: [README.md](README.md). Learnings for next time: [PICK_PLAYBOOK.md](../PICK_PLAYBOOK.md).
