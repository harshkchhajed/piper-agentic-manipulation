# Agentic AI Pick-and-Place on a PiPER arm

An AI agent (Claude Opus 5.5 in Claude Code) finds objects and picks and places them with an AgileX PiPER 6-DoF arm.
It is directed in plain English, and its only external sensor is one uncalibrated webcam: no depth camera, no markers,
no ground truth. It works out depth with the arm itself, by touch.

![The agent pinch-lifts the grey duct tape by its wall and moves it to the stack site (real arm, 4x speed)](docs/images/demo_pinch_move.gif)

*Real arm, 4x speed (2026-10-22): the roll is too wide for the gripper, so the agent pinches its wall and carries it.*

This workspace is **built on [ARBot](#built-on-arbot)**, the ROS 2 teleoperation stack for the PiPER arm developed at
The Cake Lab, Worcester Polytechnic Institute (WPI). It contains everything used in the real-arm runs of
2026-10-21 and 2026-10-22:
- **ARBot:** the ARBot ROS 2 stack (PiPER driver, IK and the PiPER Mission Control dashboard);
- **Agent tools:** kinematics, guarded motion, touch probing, pick-and-place, camera model, synced recording;
- **Playbook:** the [lessons the agent reads before every new task](docs/PICK_PLAYBOOK.md).

## Results

Every task was run on the real arm, with the agent given only the operator's words. All results below, including the
failures, come from the recorded runs; no hardware damage occurred in any of them (26 grasp attempts in total).

| Date | Task (operator's words, short) | Result | Time | Grasps OK / tried |
|---|---|---|---|---|
| 10-21 | Pick the chalk box, place it right of the tape; no ground truth ([log](docs/claude_pick_2026-10-21/MISSION_LOG.md)) | **Done** on the 2nd attempt | 2 h 16 min | 1 / 2 |
| 10-21 | Tapes on one side, chalk box in the centre, tools on the other; 30 min ([log](docs/claude_sort_2026-10-21/MISSION_LOG.md)) | **4 / 5** in place; the chalk box was pushed out of reach | 21 min 43 s | 2 / 6 |
| 10-22 | Real-arm validation of this workspace, then a pick-and-place ([log](docs/claude_lab_2026-10-22/MISSION_LOG.md)) | **Done** (camera recalibrated after it was moved mid-test) | 25 min | 1 / 1 |
| 10-22 | Put the yellow tape inside the grey duct tape ([log](docs/claude_lab_2026-10-22/MISSION_LOG.md)) | **Done**: released in the air over the hole. The 1st grasp missed (depth); the 2nd used the operator's hint "5 cm in front" | 19 min | 1 / 2 |
| 10-22 | Take the yellow tape out of the grey tape, set it beside the pliers; put the spinner in the grey tape ([log](docs/claude_lab_2026-10-22/MISSION_LOG.md)) | Yellow tape **done**, by pinch-lifting the grey tape off it and putting it back (after the operator's hint that the grey tape could be moved). Spinner **not done**: 3 misses pushed it out of reach | 16 min (yellow) | 4 / 4, spinner 0 / 3 |
| 10-22 | Stack: duct tape in the centre, chalk box flat on it, then the yellow and the black tape; 20 min ([log](docs/claude_lab_2026-10-22/MISSION_LOG.md)) | **Not finished**: duct tape centred; the light chalk box could not be grasped reliably (see [limitations](#known-limitations)) | — | duct 1 / 1, box 0 / 7 |

**Start and end of each task** (the webcam the agent sees):

| | |
|---|---|
| 10-21 pick | ![](docs/images/results/2026-10-21_pick.jpg) |
| 10-21 sort | ![](docs/images/results/2026-10-21_sort.jpg) |
| 10-22 pick-and-place | ![](docs/images/results/2026-10-22_pick_place.jpg) |
| 10-22 yellow tape into the grey tape | ![](docs/images/results/2026-10-22_drop_in_tape.jpg) |
| 10-22 yellow tape out of the grey tape (pinch) | ![](docs/images/results/2026-10-22_unpack_with_pinch.jpg) |
| 10-22 stack (not finished) | ![](docs/images/results/2026-10-22_stack_attempt.jpg) |

**Speed-up from the playbook:** time to the first placed object fell from 2 h 16 min (10-21, first run) to under
8 min (10-21 sort) once the lessons were written down.

**Software checks** (no hardware), as of the last commit:
- **Build:** 9/9 packages build clean from `/opt/ros/humble` only.
- **`piper_agentic` tests:** 9/9. Kinematics and IK match the original development code to 1e-12, plus regression tests for
  the 10-22 options and the offline contact analyser on real probe data.
- **Dashboard tests:** unit and API 43/43; end-to-end smoke in Gazebo 12/12; record → replay → repeatability 5/5.

## How it works

```
 operator ──plain English──▶ Claude Code agent ──▶ plan checks ──▶ ROS 2 stack (this workspace) ──▶ PiPER arm
   ▲  sets rules, can stop       │ writes/runs the       IK, joint margins,  piper driver (CAN), 200 Hz
   │                             │ piper_agentic tools   mat clearance       feedback, gripper
   │                             ▼
   │               live webcam (MJPEG) ◀── the agent's only eyes
   └──────────────── PiPER Mission Control dashboard: live 3D twin, webcam panel, record & replay
```

**Seeing depth without a depth sensor:**
- **Touch:** the arm is the depth sensor. The agent detects contact from the shoulder joints' effort; on the foam mat,
  position error alone misses it.
- **Camera:** the webcam gives sideways position. Its pinhole model is fitted from the arm's own fingertip positions:
  it moves the fingertip to known points and reads where they appear (10-22 refit: 0.35 px RMS).

**Safety:**
- **Before motion:** every motion is planned and checked first (IK along every line, joint-limit margins, fingertip
  clearance above the mat).
- **During motion:** runtime guards (joint error, path deviation, stale feedback, gripper-opening window) stop the arm
  and hold it. On 10-22 the gripper-opening check caught every missed grasp before anything was carried.

## Packages

| Package | What it does |
|---|---|
| `piper` | PiPER CAN driver. Commands on `/joint_states` (speed % in `velocity[6]`), feedback on `/joint_states_single`, gripper on `/gripper_cmd`, `/enable_srv`. It holds the measured pose before every enable. |
| `piper_msgs` | Driver messages and services |
| `piper_description` | URDF and meshes (dashboard 3D twin) |
| `piper_gazebo` | Gazebo simulation of the arm |
| `piper_ik_to_controller` | Pose filter + C++ Newton-Raphson IK with an OSQP safety QP. The dashboard stack and its record/replay use it; the pick tools below stream joint commands directly. |
| `piper_teleop_bridge` | Gripper relay started with the IK, plus the phone/camera teleop bridges |
| `piper_eval_msgs` | Teleop metric messages read by the dashboard |
| `piper_dashboard` | **PiPER Mission Control**: one-click sim/real stack, live 3D twin, webcam panel, record, replay, repeatability |
| `piper_agentic` | The agent's tools (below) |

### `piper_agentic` tools

Run every tool as `ros2 run piper_agentic <name>.py`.

| Tool | Purpose |
|---|---|
| `arm_joint_test_ros.py` | `Tester`: guarded joint streaming (joint-error, drift and stale-feedback guards), SAFE pose. Feedback on `/joint_states_single` (`--fb` to change) |
| `arm_pick_ros.py` | IK along straight lines with joint margins; the shared pick helpers |
| `arm_touch_probe.py` | Guarded straight-down touch probing (logs every sample with joint efforts) |
| `probe_effort_offline.py` | Re-reads a probe log: CONTACT / UNCERTAIN / none per probe, from the effort trend |
| `arm_topdown_pick_place.py` | Top-down pick-and-place in two stages, `hover` then `go`; options for pinching, tall carries and releasing in the air (below) |
| `arm_slide_pick_place.py`, `arm_side_pick_place.py` | Slide grasp and tilted side grasp (both failed on the real arm; kept for reference) |
| `cam_ref_grab.py`, `cam_fit_refs.py`, `cam_calib_arm.py` | Joint-stamped webcam frames; pinhole fit and back-projection from fingertip references |
| `webcam_preview.py` | Webcam MJPEG stream on `http://127.0.0.1:8767/stream` (the agent's eyes; also feeds the dashboard panel) |
| `sync_record.py`, `webcam_sync_record.py`, `video_sync_align.py` | Dashboard screen + webcam + rosbag on one clock; delay alignment |
| `fake_piper_driver.py` | Software stand-in for the arm (joints, gripper, enable service, optional object width), for testing without hardware |

The library modules are `piper_agentic.kinematics` (arm chain + TCP, from `urdf/piper_arm_chain.urdf`),
`piper_agentic.arm_kinematics` (FK, Jacobian) and `piper_agentic.dls_ik` (damped-least-squares IK).

### Examples from the runs

All positions are in the arm base frame (m): x forward toward the camera, y to the arm's left. Heights are fingertip
heights; the foam mat's surface is at −0.0175. Always run `--dry` first, then `hover`, check the camera, then `go`.

**Plain top-down pick-and-place** (10-22, yellow tape moved 3.5 cm):

```bash
ros2 run piper_agentic arm_topdown_pick_place.py hover --x 0.375 --y -0.0175 --top -0.003 --mat-z -0.0175 \
    --place-x 0.41 --place-y 0.0 --via 0.395,-0.01 --lift 0.025 --a-off 0.0,0.03 --width 0.059 --j5-margin 6
```

**Drop into a container** (10-22, yellow tape into the 48 mm-tall duct tape). `--carry-tip` carries above the rim;
`--lift-tip` lifts low first, because straight-down reach is short at r ≈ 0.41 m. `--rel-tip` releases in the air above
the hole:

```bash
ros2 run piper_agentic arm_topdown_pick_place.py hover --x 0.391 --y 0.132 --top -0.003 --mat-z -0.0175 \
    --place-x 0.349 --place-y -0.146 --via 0.33,0.0 --a-off 0.0,0.02 --width 0.059 \
    --lift-tip 0.020 --carry-tip 0.0515 --rel-tip 0.048 --j5-margin 6
```

**Move a container by pinching its wall** (10-22, the duct tape is 10 cm across, wider than the 70 mm gripper).
`--open-w 0.035` opens partway so one finger goes inside the roll and one outside; `--grasp-tip` pinches 12 mm below
the rim (+0.033). The gripper is turned so the fingers close across the wall (`--yaw -90`: fingers along x, at the back
wall).

```bash
ros2 run piper_agentic arm_topdown_pick_place.py hover --x 0.303 --y -0.146 --yaw -90 --top 0.033 --mat-z -0.0175 \
    --clear 0.008 --grasp-tip 0.021 --open-w 0.035 --width 0.014 --lift-tip 0.066 --carry-tip 0.045 \
    --via 0.345,-0.113 --place-x 0.384 --place-y -0.08 --rel-tip 0.022 --a-off 0.0,0.01 --j5-margin 6
```

This is how the agent took the yellow tape out of the grey tape: it lifted the grey tape off the yellow one, picked
the yellow tape, then put the grey tape back.

## Requirements

- Ubuntu 22.04, ROS 2 Humble.
- `sudo apt install python3-pip can-utils ethtool ffmpeg x11-utils python3-opencv python3-scipy python3-aiohttp ros-humble-xacro`
- `pip3 install piper_sdk` (tested with 0.6.1; it pulls in `python-can`).
- The remaining ROS dependencies:

  ```bash
  rosdep install --from-paths src --ignore-src -r -y
  ```

## Build

```bash
git clone https://github.com/harshkchhajed/piper-agentic-manipulation.git ~/piper_agentic_ws
cd ~/piper_agentic_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

Don't source another workspace that also contains `piper*` packages in the same terminal: the package names would
collide.

## Quick start

**1. Software only: the fake driver.** No arm, no CAN. This runs the real pick script end to end:

```bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
ros2 run piper_agentic fake_piper_driver.py --object-width 0.0554 &
ros2 run piper_agentic arm_topdown_pick_place.py hover --j5-margin 6 --dry   # plan only
ros2 run piper_agentic arm_topdown_pick_place.py hover --j5-margin 6
ros2 run piper_agentic arm_topdown_pick_place.py go    --j5-margin 6        # closes at 55.4 mm, places, SAFE
```

**2. Simulation with the dashboard:**
- Run `ros2 run piper_dashboard dashboard` and open http://localhost:8080.
- Choose **Simulation**, then **Start stack**.

**3. The real arm:**
- Bring CAN up once per boot or replug: `bash can_activate.sh can0 1000000` (needs sudo).
- Run `ros2 run piper_dashboard dashboard`, choose **Real PiPER**, then **Start stack**. Or start only the driver:
  `ros2 launch piper start_single_piper.launch.py can_port:=can0`.
- **Start recording before the first motion.** This also serves the webcam stream (use `--no-screen` if the dashboard
  window is not open):

  ```bash
  ros2 run piper_agentic sync_record.py --out ~/piper_agentic_logs/<run>/take1 --window-title "PiPER Mission Control - Brave"
  ```

  Without recording, start the stream alone with `ros2 run piper_agentic webcam_preview.py`.
- Follow the [playbook](docs/PICK_PLAYBOOK.md):
  1. Check the camera model.
  2. Get a coarse position from the camera.
  3. Touch-probe height and edges.
  4. Run `--dry`, then `hover`.
  5. Check the camera at hover.
  6. Run `go`.

Logs, probe CSVs and stills go to `$PIPER_AGENTIC_LOGS` (default `~/piper_agentic_logs`). Recordings are large (about
0.3–1.8 GB per take) and are not part of this repository.

## Safety

- **Emergency stop:** keep the arm's hardware e-stop within reach. The dashboard's STOP ALL ends its programs; it is
  **not** an e-stop.
- **Disabling the motors:** never disable them with the arm in the air, because it falls. Bring it to the zero pose
  first.
- **Every pick, probe and calibration script:**
  - plans and checks the whole motion before moving;
  - supports `--dry` (plan only, no hardware call);
  - rejects unknown flags (a typo such as `--dryrun` exits with an error instead of moving the arm) and requires the
    motion coordinates explicitly, unless `--use-lab-defaults` asks for the author's lab values;
  - holds the measured pose when a guard fires;
  - leaves the motors enabled.
- **Never run `joint_state_publisher`, `joint_state_publisher_gui` or any display/RViz launch in the same ROS domain
  as the real driver.** The driver listens on `/joint_states` and uses 100 % speed when a `JointState` has no
  velocity, so such a publisher can make the real arm move at full speed. Use a different `ROS_DOMAIN_ID` for
  visualisation.
- **Obstacles:** the planners check clearance from the mat only, not from objects. Route carries (`--via`,
  `--carry-tip`) around anything tall yourself.
- **Working practice:** move slowly the first time (low speed %), keep people out of the workspace, and test new code
  with the fake driver first.

## Known limitations

What went wrong in the runs, and what the [playbook](docs/PICK_PLAYBOOK.md) now says about it:
- **The camera's depth (x) is weak**, and the model is only accurate near its reference points. Off to the side of
  where it was calibrated it was 1–3 cm off. Calibrate near the target, and confirm depth by touch.
- **Light objects on the foam mat.**
  - They slide when pushed, and sliding is invisible to a position guard (10-21 chalk box, 10-22 spinner).
  - The effort contact detector is reliable for short vertical probes (at most 4 mm below the expected top). With the
    gripper rotated over a light box it gave false contacts (10-22 stack), so grasping such a box is still unsolved here.
- **Objects close to the 70 mm opening** (the 6 cm chalk box) leave about 5 mm per side, which needs touch-accurate
  edges before the first grasp.
- **Straight-down reach:** hovering works to about r 0.42 m and a low grasp to about 0.45 m. Tilted grasps reach
  further but tipped or pushed objects in every attempt.

## The agent workflow

The agent ran in Claude Code with access to this workspace, a shell and the webcam stream.

**The operator:**
- sets the task and the rules (no ground truth, time limits, safety rules);
- can stop the arm;
- judges the reasoning.

**The agent:**
- reads [docs/PICK_PLAYBOOK.md](docs/PICK_PLAYBOOK.md) first, including the operator rules in its section 5;
- localises objects with the camera and touch probing;
- plans and runs each arm motion with the `piper_agentic` tools, inside software guards: dry run first, then the staged motion, with a camera check at hover.

The mission logs give the conversation, timestamps and failures of the 10-21 runs.

## Tests

```bash
cd ~/piper_agentic_ws && source install/setup.bash
python3 -m pytest src/piper_agentic/test     # kinematics/IK golden data, option plans, contact analyser
python3 -m pytest src/piper_dashboard/test   # dashboard unit and API tests
python3 src/piper_dashboard/test/e2e_smoke.py --sim                  # Gazebo end to end (~2 min)
python3 src/piper_dashboard/test/dashboard_record_replay_check.py    # record -> replay -> ITV in Gazebo
```

The end-to-end smoke test includes a CPU-throttle check: run it in the `performance` power profile.

## Built on ARBot

This workspace builds directly on **ARBot**, the ROS 2 system for intuitive teleoperation of the AgileX PiPER arm (a
phone/AR app or camera + IMU hand tracking, the PiPER Mission Control dashboard, recording, replay and repeatability
analysis). ARBot was developed by researchers at **The Cake Lab, Worcester Polytechnic Institute (WPI)**. The driver
integration, IK stack, dashboard and evaluation tools here are theirs. Full credit for ARBot goes to its researchers
and to WPI.

- **Code:** [github.com/cake-lab/ARBot](https://github.com/cake-lab/ARBot) (MIT)
- **Paper:** Harsh Chhajed and Tian Guo. 2026. *ARBot: A High-Fidelity Robotic Manipulator Teleoperation Framework for
  Human-Centered Augmented Reality Evaluation.* In Proceedings of the ACM Multimedia Systems Conference 2026 (MMSys '26),
  pp. 409–415. [doi:10.1145/3793853.3799807](https://doi.org/10.1145/3793853.3799807)

If you use this workspace, please cite ARBot:

```bibtex
@inproceedings{10.1145/3793853.3799807,
  author    = {Chhajed, Harsh and Guo, Tian},
  title     = {ARBot: A High-Fidelity Robotic Manipulator Teleoperation Framework for Human-Centered Augmented Reality Evaluation},
  booktitle = {Proceedings of the ACM Multimedia Systems Conference 2026},
  series    = {MMSys '26},
  year      = {2026},
  pages     = {409--415},
  publisher = {Association for Computing Machinery},
  isbn      = {9798400724817},
  doi       = {10.1145/3793853.3799807},
  url       = {https://doi.org/10.1145/3793853.3799807}
}
```

The agentic layer (`piper_agentic`) was built by Harsh Chhajed (WPI) on top of ARBot, working with Claude (Anthropic)
in Claude Code.

## Licenses

| Package | License |
|---|---|
| `piper_agentic`, `piper_dashboard`, `piper_ik_to_controller`, `piper_teleop_bridge`, `piper_eval_msgs`, documentation, workspace files | MIT, see [LICENSE](LICENSE) (The Cake Lab @ WPI) |
| `piper` (AgileX driver, modified) | Apache-2.0, see [src/piper/LICENSE](src/piper/LICENSE) |
| `piper_msgs` (AgileX) | Apache-2.0, as declared in its `package.xml` |
| `piper_description`, `piper_gazebo` (AgileX) | MIT, the license of the upstream [agilexrobotics/piper_ros](https://github.com/agilexrobotics/piper_ros) |

The `test_copyright.py` / `test_flake8.py` / `test_pep257.py` files are the standard ament templates (© Open Source
Robotics Foundation, Apache-2.0).

## Acknowledgements

- **ARBot** and its researchers at The Cake Lab, WPI: the foundation of this workspace (see above).
- **AgileX Robotics** for the PiPER arm, `piper_sdk` and the original `piper_ros` driver, description and Gazebo
  packages.
- **Anthropic** (Claude Code, Claude Opus 5.5): the agent in these runs.
