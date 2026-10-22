# PiPER table pick and place: playbook (from PIPER-PICK-01, 2026-10-21)

Read this first when asked to find and pick an object on the lab table with no ground truth. The first run took
2 h 16 min ([mission log](claude_pick_2026-10-21/MISSION_LOG.md)); about 85 % of that was work this file makes
unnecessary.

**Target: under 30 minutes from task to object placed.**

**In this workspace:** every tool named below is in the `piper_agentic` package, so run it as `ros2 run piper_agentic <name>.py`. Logs go to `$PIPER_AGENTIC_LOGS` (default `~/piper_agentic_logs`) and the camera references are in `share/piper_agentic/config/`. Paths in the mission logs (`scripts/hw_tests/`, `eval_logs/`, `take*/`) refer to the original development workspace; the recordings are not included.

## 1. Fixed facts

These hold unless the hardware changed. Re-check one or two of them cheaply; don't re-derive them.

**Driver and topics.** Use the dashboard REAL stack, with control through ROS 2 only (never the SDK):
- Arm commands: `/joint_states`, arm joints only, speed % in `velocity[6]`.
- Feedback: `/joint_states_single`.
- Gripper: `/gripper_cmd`, a Float32 width in m, maximum 0.07.
- `arm_joint_test_ros.py` `Tester` (package `piper_agentic`) wraps all of this with guards.

**Frame.** The arm base frame: x points forward toward the webcam, y to the arm's left, z up from the mounting plate.
- In the camera image, the arm's left (+y) appears on the **right**.

**Gripper geometry:**
- Fingertip = TCP + 0.038 m along the gripper axis, from the finger mesh. Every script uses 0.038 (`arm_pick_ros.TIP`
  was a conservative 0.052 until 2026-10-22).
- Closed fingertips cover ±7 mm along the closing axis and ±10 mm across it.
- Open, the inner faces are 70 mm apart and the outer faces 84 mm.
- With the gripper pointing straight down (`Ry(180)`), the fingers close along base **y**.

**Table:**
- The foam mat's surface is at fingertip z = **−17.5 mm**.
- The tape roll used in the first run was centred at (0.360, −0.026), 7.5 cm across, top at −3 mm. It may have moved.

**Straight-down ("pitch 0") reach.** The binding joint is **j5** (limit ±70°). Use `--j5-margin 6`, which leaves
10° on the other joints. The runtime guard stops at 5° from any limit.

| Radius r (m) | Highest TCP z (m) |
|---|---|
| ≤ 0.39 | 0.08 |
| 0.42 | 0.06 |
| 0.45 | 0.03 |
| 0.47 | 0.00 |

- To hover above an object of top height h, you need TCP ≥ h + 0.038 + about 0.012.
- A tilted gripper reaches further, but the user wanted pitch 0. Ask before tilting.

**Camera.** The Logitech BRIO sits at about (1.24, −0.07, 0.34) m and looks back at the arm; f ≈ 493 px at 960×540.
- Columns (y) are measured well: about 5.4 px per cm at x 0.40.
- Rows barely change with x: about 2–3 px per cm. **Depth (x) is the camera's weak axis.**
- Never move toward an object based on its camera x alone. That is how attempt 1 tipped the box.

## 2. Fast procedure

**Step 0. Pre-flight (3 min):**
- Check the stack is up (feedback on `/joint_states_single`) and the arm is enabled and at SAFE `[0, .5, -.5, 0, 0, 0]`.
- Start the recording: `ros2 run piper_agentic sync_record.py --out ~/piper_agentic_logs/<run>/take1 --window-title "PiPER Mission Control - Brave"`.
  The recorder takes the camera and serves the preview itself, so stop `webcam_preview.py` first.
- Start the frame grabber: `ros2 run piper_agentic cam_ref_grab.py <dir>`. It stamps every frame with the measured joints.

**Step 1. Check the camera (5 min):**
- `cam_fit_refs.py cam_refs_2026-10-21.csv` reproduces the camera model.
- Move the hovering gripper to 2 or 3 known points and read the fingertip pixels from zoomed frames.
  - **Within 3 px of the prediction:** the camera hasn't moved, so reuse the model.
  - **Otherwise:** collect 8–12 fresh references at two heights and spread in x and y, then refit. Trust the fit when
    leave-one-out error is under about 2 px.
- **Read the pixels at 1080p if needed.** The take's `webcam/video.mp4` only becomes readable after the take stops.

**Step 2. Coarse object position from the camera (5 min):**
- Look at a 1080p crop. Is the object lying flat, standing, rotated?
- Back-project its top-face corners with `cam_fit_refs.py --px "u,v;..." --z "h1,h2,h3"` for several candidate heights.
- The y estimate is good to about ±5 mm. x moves 2–3 cm for every 1 cm of assumed height.

**Step 3. Height and edges by touch (10 min):**
- Use `arm_touch_probe.py --j5-margin 6` with **effort detection on**: `--ignore-above` set about 4 mm above the
  expected top. **Not lag-only.**
- Hover at least 12 mm above the expected top, so the effort trend has 3 s of free descent to fit.
- Set the floor no more than 4 mm below the expected top.
- **Always re-read the log offline** with `probe_effort_offline.py probe_<time>.csv`.
  - It prints CONTACT / UNCERTAIN / none per probe, from j2's unloading at the end of the descent and its rise over the
    last 1.5 mm, in sd of the free descent. Firm presses read 18–28 sd; edge touches on a light object 5–13 sd.
  - The reported surface reads 2–3 mm below the true top on the foam (the press ramps in).
  - Re-probe UNCERTAIN points. Online triggers both missed and false-fired on this mat (2026-10-22: a false trigger
    12 mm above a tape top, and a real contact missed).
- **Edges:** run lines of probes 4 mm apart across each edge. Edge = first hit minus the 7 mm footprint. Use the midpoint
  of the two edges, which doesn't depend on the footprint.
- **Height ↔ x:** the touched height picks the right camera x from Step 2. Make sure the probe hits and misses agree with
  it.

**Step 4. Choosing the grasp:**
- Close the gripper across a side **≤ 64 mm**; at 60 mm you have about ±5 mm per finger.
- Grasp with the fingertips about 8 mm above the mat.
- Make sure the grasp point is reachable (table above) and the hover point too. If the hover isn't reachable, approach
  from the inner (arm) side at low height.

**Step 5. Execute (5 min).** Use `arm_topdown_pick_place.py` with `--x --y --top --mat-z --place-x --place-y --width --j5-margin 6`:
1. `--dry` first.
2. Stage `hover`.
3. **Check the camera:** both open fingers must sit outside the object's edges, compared at the same depth.
4. Stage `go`. It checks that the gripper opening is between width − 15 mm and width + 6 mm, then lifts, carries over a
   high inner waypoint and sets down.
5. Pick the place point at least 3 cm clear of other objects, given the object's footprint.

**Step 6. Close out:** stop the take (`touch <take>/STOP`), restart `webcam_preview.py`, save stills, write the run log.

## 3. Traps already hit (don't repeat)

| Trap | Symptom | Rule |
|---|---|---|
| Objects on the foam mat sink when pressed | Lag-only probes found **nothing** over the box (23 empty probes) | Use effort. Analyse offline. |
| Camera depth | Box 3–7 cm off; attempt 1 tipped it | Camera gives y. Touch (or occlusion) gives height and x. |
| Two hypotheses both fit the data | 40 min spent on "tall and far" | Design one cheap test that separates them. Occlusion: lower the tip behind the suspected object and see whether it disappears. |
| Tilted probe | Many effort false alarms | Probe straight down only. |
| `n.pause()` after a hand-written stream loop | Holds the *previous* target, guard aborts | Append the streamed target to `n.log` (done in `arm_topdown_pick_place.py`; **still open in `arm_side_pick_place.py`**). |
| `pkill -f <pattern>` / `pgrep -f` + kill | Kills its own shell (hit twice) | Use `ps -eo pid,args \| grep "[n]ame"` and kill the PID. |
| Sliding fingers past a light object (2026-10-21 sort run) | Fingers pushed the chalk box ~6 cm out of reach. The 4 mm line guard never tripped (a light box slides) | A position guard can't detect a push. Know x to ±1 cm *before* sliding (bracket it with two fingers or a probe), and check the image after each slide; stop if the object moved. |
| Descending onto a thin, tall, standing object (2.2 cm × 6 cm box) | A tilted finger landed on its top edge and tipped it flat; the guard fired ~5 mm after contact | Before descending, check finger clearance in **both** axes: the image checks y only, so x needs a measurement. If the object is out of reach upright, say so early instead of trying increasingly marginal grasps. |
| Camera model away from its references | 1.3 cm y bias at y −0.07, worse further −y, x unknown | Fit references near the work area. Compare object and gripper **in the same frame** (hover check) and correct from that. |
| Webcam | Only one process can open it; the dashboard panel froze when the stream ended | The recorder serves port 8767; the panel now reconnects every 15 s. |
| Motors off in the air | Arm drops | Bring it to the zero pose first; never disable mid-air. |
| Old driver | Snapped to zero on enable | Fixed in `9d48d8a`. Run check B2 if the driver changes. |

## 4. When to stop and report

- Two position estimates wrong by more than their stated error.
- A guard abort you can't explain.
- A grasp that needs more than ±3 mm accuracy.
- An object outside reach at pitch 0.

Park at SAFE with the motors on, then report. Never retry blind.

## 5. Operator rules (expert debrief, 2026-10-22)

From the user's long experience with agentic AI on robot arms, after the 2026-10-22 lab tasks. Check every plan
against these:

1. **Keep the camera's line of sight to the object.** Never plan an approach, hover or wrist orientation that puts the
   arm between the camera and the target. Occlusion adds uncertainty, and the goal is maximum confidence.
2. **Top-down (pitch 0, straight down) first.** Dry-run a straight-down plan right on top of the object before
   considering any tilt. On 2026-10-22 the spinner was still reachable straight down, but a tilted grasp was tried
   instead; three misses pushed it out of reach.
3. **No needless homing.** After a pick, place or failed attempt, if the next move is nearby, go straight to the next
   hover / pre-grasp and plan there. Return to SAFE only when the next work is far away or at the end.
4. **Think in goal-equivalent alternatives.** "Put X in the tape" can also be done by placing the tape over X: move
   the container or obstacle when the object itself is hard. (The yellow-tape task worked by moving the grey tape.)
5. **Record first:** start `sync_record.py` before the first motion. There were no videos of the 2026-10-22 tasks.
