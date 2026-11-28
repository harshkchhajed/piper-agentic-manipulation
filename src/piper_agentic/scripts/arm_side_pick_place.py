#!/usr/bin/env python3
"""Side-grasp pick-and-place of an upright box on the table (2026-10-21, the chalk-box demo). Arm moves!

Box centre (--box-x, --box-y, arm base frame) and the mat height (--mat-z, touch-probed) are inputs; the box is grasped
from the side at --grip-h above the mat (TCP), the gripper pointing radially away from the base and tilted 35 deg down
(fingers close horizontally, perpendicular to the approach; pads vertical), lifted, carried --lift above, and set down at
(--place-x, --place-y). The TCP moves horizontally along the radial line on the approach.
Sequence: SAFE -> above the pre-grasp (joint move) -> down to grasp height -> approach along the radial line at 1 cm/s
(contact guard) -> close + check the gripper opening (nothing caught -> open, back out, abort) -> lift -> carry -> lower
to 3 mm above the mat -> open -> back out -> up -> SAFE. Every Cartesian segment is solved by IK first (joint
continuity, joints >= 10 deg inside the limits) and checked for clearance (gripper >= 1 cm above the mat); nothing moves
unless the whole plan passes. Webcam stills at the key moments -> --stills dir (stream http://127.0.0.1:8767/stream).
Guards while moving: joint error > 8 deg, fingertip off its line > 6 mm on the approach (a finger hit the box), stale
feedback, arm error flag -> hold the measured pose and stop (motors stay enabled).
Driver: the dashboard REAL stack (arm-only joint commands on /joint_states, feedback /joint_states_single, /gripper_cmd).
Usage: arm_side_pick_place.py --box-x 0.39 --box-y 0.19 --place-x 0.36 --place-y -0.12 --mat-z -0.0175 [--grip-h 0.055]
       [--lift 0.08] [--stills DIR] [--dry]
"""
import math, os, sys, time, urllib.request
import numpy as np
import rclpy
from std_msgs.msg import Float32
from scipy.spatial.transform import Rotation as Rot, Slerp
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_joint_test_ros as T
import arm_cli
import arm_pick_ros as PK
from piper_agentic import dls_ik
from piper_agentic import kinematics as S

TIP, LAG_TOL = 0.038, math.radians(8)
RNG = np.random.default_rng(0)


def R_side(u, up, tilt=35.0):
    """Gripper pointing outward along u (unit, horizontal), tilted `tilt` deg DOWN (a horizontal gripper is not reachable at
    these radii/heights: offline map 15:0x); tilting about the closing axis keeps the fingers closing horizontally, so the
    pads stay vertical (parallel to the box sides). up = +1 / -1: the two 180 deg rolls about the approach axis."""
    yaw = math.atan2(u[1], u[0])
    return (Rot.from_euler('z', yaw) * Rot.from_euler('y', math.radians(90 + tilt)) * Rot.from_euler('z', 0 if up > 0 else math.pi)).as_matrix()


def ik(K, p, R, seeds):
    m10 = math.radians(10); lo, hi = K.lo + m10, K.hi - m10
    for s in seeds:
        q, ep, eo = dls_ik.solve(K, p, R, np.clip(s, lo, hi), lo, hi, iters=150, w=0.3)
        if ep < 0.002 and eo < math.radians(2):
            return q
    return None


def line(K, p0, p1, R0, R1, q0, step=0.004):
    """Joint path for the straight TCP line p0 -> p1 with orientation slerped R0 -> R1, warm-started from q0."""
    n = max(2, int(np.ceil(np.linalg.norm(p1 - p0) / step)) + 1); sl = Slerp([0, 1], Rot.from_matrix([R0, R1])); Q = []; q = q0
    for u in np.linspace(0, 1, n):
        qq = ik(K, p0 + u * (p1 - p0), sl(u).as_matrix(), [q])
        if qq is None or (Q and np.abs(qq - Q[-1]).max() > math.radians(6)):
            raise T.Abort(f'IK fails or jumps at TCP {np.round(p0 + u * (p1 - p0), 3)}')
        Q.append(qq); q = qq
    return np.array(Q)


def low_z(K, q):
    """Lowest point of the gripper: TCP, fingertip and the finger corners (+-0.03 m along tool x and y) - and joint origins."""
    p, Rm, fr = K.fk(q, with_frames=True)
    pts = [p, p + Rm @ [0, 0, TIP]] + [p + Rm @ np.array([a, b, c]) for a in (-0.03, 0.03) for b in (-0.035, 0.035) for c in (-0.04, TIP)]
    return min(v[2] for v in pts), min(f[1][2] for f in fr[1:])


def grab(path):
    try:
        r = urllib.request.urlopen('http://127.0.0.1:8767/stream', timeout=3); buf = b''; got = []
        while len(got) < 3:
            buf += r.read(65536); s = buf.find(b'\xff\xd8'); e = buf.find(b'\xff\xd9', s + 2)
            if s >= 0 and e >= 0: got.append(buf[s:e + 2]); buf = buf[e + 2:]
        r.close(); open(path, 'wb').write(got[-1])
    except Exception as ex:
        print(f'  (still {os.path.basename(path)} not saved: {ex})')


def main():
    arm_cli.strict_args(__doc__, ('--box-x', '--box-y', '--place-x', '--place-y', '--mat-z', '--grip-h', '--lift', '--stills'), ('--dry',),
                        ('--box-x', '--box-y', '--place-x', '--place-y', '--mat-z'))
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    bx, by, px, py, mat = fa('--box-x', 0.39), fa('--box-y', 0.19), fa('--place-x', 0.36), fa('--place-y', -0.12), fa('--mat-z', -0.0175)
    gh, lift, stills, dry = fa('--grip-h', 0.055), fa('--lift', 0.08), fa('--stills', ''), '--dry' in sys.argv
    assert 0.25 <= math.hypot(bx, by) <= 0.47 and 0.25 <= math.hypot(px, py) <= 0.47 and 0.03 <= gh <= 0.09 and 0.03 <= lift <= 0.12
    K = S.kin(); zg = mat + gh
    ub = np.array([bx, by]) / math.hypot(bx, by); up_ = np.array([px, py]) / math.hypot(px, py)
    Cb, Cp = np.array([bx, by, zg]), np.array([px, py, zg + 0.003])
    best = None
    for side in (1, -1):                       # tool x up or down: whichever the IK reaches with joints well inside limits
        try:
            Rb, Rp = R_side(ub, side), R_side(up_, side)
            j1 = math.atan2(by, bx)
            seeds = [np.r_[j1, np.radians(v)] for v in ([60, -40, 0, 30, 0], [80, -60, 0, 40, 90], [40, -30, 0, 50, -90], [90, -80, 0, 70, 0])]
            seeds += [K.lo + (K.hi - K.lo) * RNG.random(6) for _ in range(300)]
            P_pre = Cb - 0.09 * np.r_[ub, 0]; P_hi = P_pre + [0, 0, lift]
            q_hi = ik(K, P_hi, Rb, seeds)
            if q_hi is None: raise T.Abort('pre-grasp (high) not reachable')
            Q1 = line(K, P_hi, P_pre, Rb, Rb, q_hi)                         # down to grasp height, 9 cm before the box
            Q2 = line(K, P_pre, Cb, Rb, Rb, Q1[-1], step=0.002)             # approach
            Q3 = line(K, Cb, Cb + [0, 0, lift], Rb, Rb, Q2[-1])             # lift
            Q4 = line(K, Cb + [0, 0, lift], Cp + [0, 0, lift - 0.003], Rb, Rp, Q3[-1], step=0.006)   # carry
            Q5 = line(K, Cp + [0, 0, lift - 0.003], Cp, Rp, Rp, Q4[-1])     # set down
            Q6 = line(K, Cp, Cp - 0.09 * np.r_[up_, 0], Rp, Rp, Q5[-1])      # back out (open)
            Q7 = line(K, Q6_end := Cp - 0.09 * np.r_[up_, 0], Q6_end + [0, 0, lift], Rp, Rp, Q6[-1])
            best = (side, q_hi, [Q1, Q2, Q3, Q4, Q5, Q6, Q7]); break
        except T.Abort as e:
            print(f'  tool-x {"up" if side > 0 else "down"}: {e}')
    if best is None:
        raise SystemExit('no feasible plan')
    side, q_hi, segs = best; names = ['down', 'approach', 'lift', 'carry', 'set down', 'back out', 'up']
    trans = np.array([PK.SAFE + (q_hi - PK.SAFE) * u for u in np.linspace(0, 1, 60)])
    for nm, Q in [('SAFE->pre-grasp', trans)] + list(zip(names, segs)):
        g, l = zip(*[low_z(K, q) for q in Q])
        print(f'  {nm:15s}: {len(Q):3d} pts, gripper lowest {min(g) * 1000:+6.1f} mm, joint origins lowest {min(l) * 1000:+6.1f} mm (mat {mat * 1000:+.1f})')
        if min(g) < mat + 0.008 or min(l) < mat + 0.04:
            raise SystemExit(f'{nm}: too close to the mat')
    print(f'plan OK (tool x {"up" if side > 0 else "down"}): grasp TCP {np.round(Cb, 3)}, place TCP {np.round(Cp, 3)}, carry height +{lift} m')
    if dry:
        return
    os.makedirs(stills, exist_ok=True) if stills else None
    shot = (lambda name: grab(os.path.join(stills, name))) if stills else (lambda name: None)
    rclpy.init(); arm_cli.sigterm_as_interrupt(); n = T.Tester(10, cmd_topic='/joint_states', fb_topic='/joint_states_single'); n.arm_only = True; rc = 0
    gp = n.create_publisher(Float32, '/gripper_cmd', 10)
    def gripper(w, secs):
        for _ in range(int(secs / 0.05)):
            gp.publish(Float32(data=float(w))); n.spin_for(0.05)
        return n.grip
    def stream(Q, v, name, line_pts=None, tol=0.006):
        dt = 0.004 / v if len(Q) > 1 else 0.1; t0 = time.time(); n.speed = 30
        while True:
            t = time.time() - t0
            if t > (len(Q) - 1) * dt + 0.8: break
            i = min(t / dt, len(Q) - 1); j = int(i); f = i - j; qc = Q[j] if j >= len(Q) - 1 else Q[j] * (1 - f) + Q[j + 1] * f
            n.send(qc); n.spin_for(0.01)
            if time.time() - n.t_fb > 0.3: raise T.Abort(f'{name}: feedback stale')
            n.check_status()
            if np.abs(n.q - qc).max() > LAG_TOL: raise T.Abort(f'{name}: joint error {math.degrees(np.abs(n.q - qc).max()):.1f} deg (blocked?)')
            if line_pts is not None:
                pm = K.fk(n.q)[0]; pc = K.fk(qc)[0]
                if np.linalg.norm(pm - pc) > tol: raise T.Abort(f'{name}: TCP {np.linalg.norm(pm - pc) * 1000:.1f} mm off its line (contact?)')
        n.speed = 10
    try:
        n.spin_for(1.5)
        if n.q is None: raise T.Abort('no joint feedback (dashboard REAL stack running?)')
        T.call_enable(n, True); shot('p0_start.jpg')
        n.move(PK.SAFE, 'SAFE', True); n.pause(0.5)
        print('  gripper open:', gripper(0.07, 1.5))
        n.move(q_hi, 'above the pre-grasp', True); n.pause(0.5)
        Q1, Q2, Q3, Q4, Q5, Q6, Q7 = segs
        stream(Q1, 0.02, 'down'); shot('p1_pregrasp.jpg')
        stream(Q2, 0.01, 'approach', line_pts=True); n.pause(0.5); shot('p2_at_box.jpg')
        g = gripper(0.0, 2.5); print(f'  closed: gripper opening {None if g is None else round(g * 1000, 1)} mm')
        shot('p3_grasped.jpg')
        if g is not None and g < 0.008:
            gripper(0.07, 1.5); stream(Q2[::-1], 0.01, 'back out'); raise T.Abort(f'nothing between the fingers (opening {g * 1000:.1f} mm)')
        stream(Q3, 0.015, 'lift'); n.pause(1.0); shot('p4_lifted.jpg')
        stream(Q4, 0.02, 'carry'); n.pause(0.5); shot('p5_over_place.jpg')
        stream(Q5, 0.01, 'set down', line_pts=True, tol=0.008); n.pause(0.5)
        gripper(0.07, 1.5); shot('p6_released.jpg')
        stream(Q6, 0.015, 'back out', line_pts=True); stream(Q7, 0.02, 'up')
        n.move(PK.SAFE, 'SAFE', True); n.pause(1.0); shot('p7_done.jpg')
        print('pick and place done: holding SAFE, motors stay enabled')
    except (T.Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM arrives as KeyboardInterrupt)
        rc = 2; print(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here(); shot('p_abort.jpg')
    finally:
        n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
