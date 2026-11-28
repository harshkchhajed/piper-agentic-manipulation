#!/usr/bin/env python3
"""Hardware test: top-down pick of a small box on the table (PiPER on its table mount), through the dashboard's REAL
driver (commands /joint_states, feedback /joint_states_single, gripper /gripper_cmd). Arm moves!

Frame = the arm base (piper base_link): x forward (away from the arm, toward the webcam), y to the arm's left, z up from
the mounting plate. Grasp: gripper pointing straight down, fingers closing along base y (rotate with --yaw 90 for x).
TCP = gripper centre (0.0976 m along the approach axis); fingertips are taken 0.052 m below the TCP (conservative).
Stages - one per run, each run first plans everything and checks it (IK reach, joint limits >= 10 deg inside, no point
of the arm below the mat + margin), prints the plan, then moves (--dry: plan only):
  A  current pose -> SAFE (joint move, 10 %) -> PRE: fingertips CLEAR m above the box top (joint move, 10 %) -> open
  B  straight down to GRASP (2 cm/s) -> close -> straight up LIFT m -> hold 3 s -> straight down -> open -> up to PRE
  C  PRE -> SAFE -> ZERO (joint moves, 10 %)
Guards while streaming (abort -> hold the measured pose, stop, motors stay enabled): joint error > 8 deg; fingertips below
mat + 1 cm or any joint origin below mat + 5 cm; a joint within 5 deg of a limit; arm error / limit flag; stale feedback.
Usage: arm_pick_ros.py A|B|C --x 0.28 --y 0.0 --box-h 0.05 --box-w 0.04 --mat-z -0.03 [--yaw 0] [--clear 0.10] [--lift 0.10] [--dry]
"""
import math, os, sys, time
import numpy as np
import rclpy
from std_msgs.msg import Float32
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_joint_test_ros as T
import arm_cli
from piper_agentic import dls_ik
from piper_agentic import kinematics as S

TIP = 0.038                                    # fingertips below the TCP along the approach axis (m; finger mesh; was a conservative 0.052 until 2026-10-22)
SAFE, ZERO = np.array([0, 0.5, -0.5, 0, 0, 0.]), np.zeros(6)
LAG_TOL, V_LIN = math.radians(8), 0.02         # streaming joint-error guard; Cartesian speed (m/s)
MARGIN = np.radians([10.0] * 6)                # IK plan margin inside each joint limit (j5 binds the straight-down reach)
# straight-down wrist configurations (deg) found offline 2026-10-21: the top-down TCP is reachable up to z ~0.11 m only
SEEDS = [np.radians(v) for v in ([0, 85, -33, 0, 43, 0], [0, 94, -44, 0, 45, 0], [0, 99, -51, 0, 46, 0], [0, 90, -47, 0, 52, 0],
                                 [0, 87, -51, 0, 59, 0], [0, 77, -41, 0, 60, 0], [0, 60, -60, 0, 60, 0])]


def ik_line(K, p0, p1, R, q_seed, step=0.005):
    """IK along the straight TCP line p0 -> p1 (orientation R), warm-started: joint path (N, 6), or raises."""
    lo, hi = K.lo + MARGIN, K.hi - MARGIN
    n = max(2, int(np.ceil(np.linalg.norm(p1 - p0) / step)) + 1); Q = []; q = q_seed.copy()
    for u in np.linspace(0, 1, n):
        p = p0 + u * (p1 - p0); best = None
        for seed in ([q] if Q else [q] + SEEDS):
            qq, ep, eo = dls_ik.solve(K, p, R, seed, lo, hi, iters=120, w=0.3)
            if ep < 0.002 and eo < math.radians(2):
                best = qq; break
        if best is None:
            raise T.Abort(f'IK: TCP {np.round(p, 3)} not reachable (straight down, joints 10 deg inside limits)')
        if Q and np.abs(best - Q[-1]).max() > math.radians(6):
            raise T.Abort(f'IK: joint jump {math.degrees(np.abs(best - Q[-1]).max()):.1f} deg along the line (branch change)')
        Q.append(best); q = best
    return np.array(Q)


def lowest(K, q):
    """(fingertip z, lowest joint-origin z) for configuration q."""
    p, R, fr = K.fk(q, with_frames=True)
    return (p + R @ np.array([0, 0, TIP]))[2], min(f[1][2] for f in fr[1:])


def check_path(K, Q, mat, name, tip_margin=0.01, link_margin=0.05):
    tips, links = zip(*[lowest(K, q) for q in Q])
    if min(tips) < mat + tip_margin or min(links) < mat + link_margin:
        raise T.Abort(f'{name}: too low (fingertips {min(tips):.3f} m, links {min(links):.3f} m; mat {mat:.3f} m)')
    return min(tips), min(links)


def stream(n, K, Q, dt, mat, name):
    """Stream the joint path Q (one point every dt s) with the guards."""
    t0 = time.time(); tq = np.arange(len(Q)) * dt
    while True:
        t = time.time() - t0
        if t > tq[-1] + 1.0:
            return
        qc = np.array([np.interp(min(t, tq[-1]), tq, Q[:, j]) for j in range(6)]); n.send(qc); n.spin_for(0.02)
        if time.time() - n.t_fb > 0.5:
            raise T.Abort(f'{name}: joint feedback stale')
        n.check_status(); qm = n.q.copy(); n.log.append([time.time() - n.t0, *qc, *qm])
        if np.abs(qm - qc).max() > LAG_TOL:
            raise T.Abort(f'{name}: joint error {np.round(np.degrees(np.abs(qm - qc)), 1)} deg')
        tip, link = lowest(K, qm)
        if tip < mat + 0.01 or link < mat + 0.05:
            raise T.Abort(f'{name}: arm too low (fingertips {tip:.3f} m, links {link:.3f} m)')
        near = [j + 1 for j in range(6) if qm[j] < T.LIM[j, 0] + T.LIMIT_MARGIN or qm[j] > T.LIM[j, 1] - T.LIMIT_MARGIN]
        if near and np.abs(qm[np.array(near) - 1]).max() > 1e-3:
            raise T.Abort(f'{name}: joint(s) {near} within 5 deg of a limit')


def main():
    arm_cli.strict_args(__doc__, ('--x', '--y', '--box-h', '--box-w', '--mat-z', '--yaw', '--clear', '--lift'), ('--dry',),
                        ('--x', '--y', '--box-h', '--box-w', '--mat-z'), stage=('A', 'B', 'C'))
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    stage = sys.argv[1] if len(sys.argv) > 1 else ''
    assert stage in ('A', 'B', 'C'), __doc__
    x, y, h, w, mat = fa('--x', 0.28), fa('--y', 0.0), fa('--box-h', 0.05), fa('--box-w', 0.04), fa('--mat-z', -0.03)
    yaw, clear, lift, dry = fa('--yaw', 0.0), fa('--clear', 0.10), fa('--lift', 0.10), '--dry' in sys.argv
    assert 0.15 <= x <= 0.40 and abs(y) <= 0.15 and 0.01 <= h <= 0.15 and 0.005 <= w <= 0.065 and -0.15 <= mat <= 0.05, 'inputs out of the tested range'
    assert lift <= 0.15 and clear <= 0.15
    K = S.kin(); R = Rot.from_euler('z', yaw, degrees=True).as_matrix() @ Rot.from_euler('y', 180, degrees=True).as_matrix()
    top = mat + h; z_tip_grasp = max(mat + 0.012, top - min(0.025, 0.6 * h))         # fingertips 2.5 cm down the box side
    P_grasp = np.array([x, y, z_tip_grasp + TIP])
    # ---- plan (always, also for a stage that does not use every part: the whole pick must be feasible). A straight-down
    # gripper reaches only ~0.11 m TCP height, so the hover clearance and the lift shrink (1 cm steps) until reachable.
    want_clear, want_lift = clear, lift
    while True:
        P_pre = np.array([x, y, top + clear + TIP]); P_lift = P_grasp + [0, 0, lift]
        try:
            Q_pre = ik_line(K, P_pre, P_pre, R, SEEDS[0])[-1:]
            Q_down = ik_line(K, P_pre, P_grasp, R, Q_pre[-1]); Q_up = ik_line(K, P_grasp, P_lift, R, Q_down[-1]); break
        except T.Abort as e:
            if clear > 0.0201 and clear >= lift - 0.01:
                clear = round(clear - 0.01, 3)
            elif lift > 0.0301:
                lift = round(lift - 0.01, 3)
            else:
                raise T.Abort(f'no feasible pick even with 2 cm hover / 3 cm lift: {e}')
    print(f'box top {top:.3f} m | TCP: pre {np.round(P_pre, 3)}, grasp {np.round(P_grasp, 3)} (fingertips {z_tip_grasp:.3f}) | '
          f'hover {clear * 100:.0f} cm (asked {want_clear * 100:.0f}), lift {lift * 100:.0f} cm (asked {want_lift * 100:.0f})')
    for name, Q in (('descend', Q_down), ('lift', Q_up)):
        tip, link = check_path(K, Q, mat, name, tip_margin=0.008); print(f'  {name}: {len(Q)} IK points, lowest fingertip {tip:.3f} m, lowest link {link:.3f} m')
    trans = np.array([SAFE + (Q_pre[0] - SAFE) * u for u in np.linspace(0, 1, 60)])
    tip, link = check_path(K, trans, mat, 'SAFE->PRE'); print(f'  SAFE->PRE joint move: lowest fingertip {tip:.3f} m, lowest link {link:.3f} m')
    print(f'  PRE joints (deg): {np.round(np.degrees(Q_pre[0]), 1)}')
    if dry:
        print('dry run: plan OK, nothing sent'); return
    rclpy.init(); arm_cli.sigterm_as_interrupt(); n = T.Tester(10, cmd_topic='/joint_states', fb_topic='/joint_states_single'); rc = 0
    n.arm_only = True                      # never let an arm command move the gripper; it has its own topic
    grip = n.create_publisher(Float32, '/gripper_cmd', 10)
    def gripper(width, secs):
        for _ in range(int(secs / 0.05)):
            grip.publish(Float32(data=float(width))); n.spin_for(0.05)
        print(f'  gripper -> {width * 1000:.0f} mm commanded, feedback {None if n.grip is None else round(n.grip * 1000, 1)} mm')
    dtl = 0.005 / V_LIN                                                               # 5 mm IK spacing at V_LIN
    try:
        n.spin_for(1.5)
        if n.q is None:
            raise T.Abort('no joint feedback on /joint_states_single (is the dashboard REAL stack running?)')
        T.call_enable(n, True)
        if stage == 'A':
            n.move(SAFE, 'SAFE', True); n.pause(1.0); n.move(Q_pre[0], 'PRE (above the box)', True); n.pause(1.0)
            gripper(0.07, 1.5)
        elif stage == 'B':
            if np.abs(n.q - Q_pre[0]).max() > math.radians(2):
                raise T.Abort('not at PRE: run stage A first')
            n.speed = 30
            stream(n, K, Q_down, dtl, mat, 'descend'); gripper(max(0.0, w - 0.02), 2.0)
            stream(n, K, Q_up, dtl, mat, 'lift'); n.speed = 10; n.pause(3.0); print('  held 3 s')
            n.speed = 30; stream(n, K, Q_up[::-1], dtl, mat, 'lower'); gripper(0.07, 1.5)
            stream(n, K, Q_down[::-1], dtl, mat, 'retreat'); n.speed = 10
        else:
            n.move(SAFE, 'SAFE', True); n.pause(1.0); n.move(ZERO, 'ZERO', True); n.pause(1.0)
        print(f'stage {stage} done: holding, motors stay enabled')
    except (T.Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM arrives as KeyboardInterrupt)
        rc = 2; print(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here()
    finally:
        n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
