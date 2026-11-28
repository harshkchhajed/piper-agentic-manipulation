#!/usr/bin/env python3
"""Top-down ("pitch 0") pick-and-place of a box lying flat on the foam mat (2026-10-21, chalk-box retry). Arm moves!

Box (touch + webcam, arm base frame): grasp point (--x, --y), box top --top and the mat --mat-z (fingertip heights, m). The
gripper points straight down, fingers closing along base y (the box's 6 cm side; max opening 70 mm). Fingertip = TCP +
0.038 m (finger mesh). Two stages, each plans the WHOLE sequence first (IK along every line, joint continuity, joints
inside the limits with --j5-margin for j5 / 10 deg for the rest, fingertip >= mat + 7 mm, joint origins >= mat + 4 cm):
  hover  SAFE -> A (inner side, high; joint move) -> open -> straight line A -> H (fingertips --clear above the box top) -> hold
  go     (at H) down to the grasp height (1 cm/s) -> close -> opening check (expects ~ box width) -> lift -> carry via a high
         inner waypoint -> lower above the place point -> set down (1 cm/s) -> open -> up -> SAFE
Guards while moving: joint error > 8 deg, TCP > 4 mm off its line on the vertical segments, stale feedback, arm error
-> hold the measured pose, motors stay enabled. Webcam stills -> --stills DIR.
Usage: arm_topdown_pick_place.py hover|go --x 0.362 --y 0.207 --top 0.0045 --mat-z -0.0175 --place-x 0.337 --place-y -0.13
       [--width 0.060] [--clear 0.012] [--lift 0.03] [--via 0.29,0.03] [--yaw 0] [--tip-above-mat 0.0085] [--j5-margin 6] [--stills DIR] [--dry]
Options added 2026-10-22 (lab tasks; each changes nothing unless given):
  --grasp-tip Z      grasp fingertip height (m) instead of mat + --tip-above-mat: e.g. pinch a tape roll's WALL 12 mm below its rim
  --open-w W         gripper opening at hover (m, default 0.07): e.g. 0.035 so one finger fits inside a roll, one outside
  --carry-tip Z      carry at this absolute fingertip height (lift, via and above the place point) instead of --lift: clears
                     tall obstacles (a 48 mm tape roll); --lift-tip Z lifts lower first where the reach is short, then rises
  --rel-tip Z        release in the air with the fingertips at Z above the place point (drop into a hole / onto a stack),
                     then rise 4 mm, instead of setting down on the mat
"""
import math, os, sys, time
import numpy as np
import rclpy
from std_msgs.msg import Float32
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_joint_test_ros as T
import arm_cli
import arm_pick_ros as PK
from arm_side_pick_place import grab
from piper_agentic import kinematics as S

TIP, LAG_TOL = 0.038, math.radians(8)
R_DOWN = Rot.from_euler('y', 180, degrees=True).as_matrix()       # fingers close along base y


TD_VALUE_FLAGS = ('--x', '--y', '--top', '--mat-z', '--place-x', '--place-y', '--width', '--clear', '--lift', '--via', '--yaw', '--tip-above-mat',
                  '--j5-margin', '--stills', '--grasp-tip', '--open-w', '--carry-tip', '--lift-tip', '--rel-tip', '--tilt-x', '--a-off')
TD_REQUIRED = ('--x', '--y', '--top', '--mat-z', '--place-x', '--place-y')


def lowest(K, q):
    p, Rm, fr = K.fk(q, with_frames=True)
    return (p + Rm @ [0, 0, TIP])[2], min(f[1][2] for f in fr[1:])


def main():
    arm_cli.strict_args(__doc__, TD_VALUE_FLAGS, ('--dry',), TD_REQUIRED, stage=('hover', 'go'))
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    stage = sys.argv[1] if len(sys.argv) > 1 else ''
    assert stage in ('hover', 'go'), __doc__
    x, y, top, mat = fa('--x', 0.362), fa('--y', 0.207), fa('--top', 0.0045), fa('--mat-z', -0.0175)
    px, py, width, clear, lift = fa('--place-x', 0.337), fa('--place-y', -0.13), fa('--width', 0.060), fa('--clear', 0.012), fa('--lift', 0.03)
    stills, dry, yaw = fa('--stills', ''), '--dry' in sys.argv, fa('--yaw', 0.0)
    via = [float(c) for c in fa('--via', '0.29,0.03').split(',')]
    PK.MARGIN[4] = math.radians(fa('--j5-margin', 10.0))
    assert PK.MARGIN[4] >= math.radians(6) and 0.30 <= math.hypot(x, y) <= 0.48 and 0.25 <= math.hypot(px, py) <= 0.43
    fo = lambda k: float(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else None   # optional float
    ct, rt = fo('--carry-tip'), fo('--rel-tip')
    assert mat < top < mat + 0.07 and 0.01 <= width <= 0.066 and 0.008 <= clear <= 0.03 and (ct is not None or 0.02 <= lift <= 0.05)
    R_G = Rot.from_euler('x', fa('--tilt-x', 0.0), degrees=True).as_matrix() @ Rot.from_euler('z', yaw, degrees=True).as_matrix() @ R_DOWN
    # --yaw: closing direction = base y rotated by yaw; --tilt-x: lean about base x (fingertips reach further along y)
    K = S.kin(); tcp = lambda xy, ztip: np.array([xy[0], xy[1], ztip]) - TIP * R_G[:, 2]
    tam = fa('--tip-above-mat', 0.0085); assert 0.002 <= tam <= 0.03
    zg = fa('--grasp-tip', mat + tam)                                                # grasp: fingertips --tip-above-mat above the mat
    ao = [float(c) for c in fa('--a-off', '-0.06,0.04').split(',')]
    A, H, G = tcp((x + ao[0], y), top + ao[1]), tcp((x, y), top + clear), tcp((x, y), zg)
    L = G + [0, 0, lift]; W = tcp(via, zg + lift + 0.005)                 # carry waypoint (--via): inner, high, around obstacles
    P = tcp((px, py), zg + 0.001); Ph = P + [0, 0, lift]; U = P + [0, 0, 0.035]
    if ct is not None:                                                   # absolute carry height (tall obstacles)
        L, W, Ph = tcp((x, y), fa('--lift-tip', ct)), tcp(via, ct), tcp((px, py), ct)
    if rt is not None:                                                   # release in the air above the place point
        P = tcp((px, py), rt); U = P + [0, 0, 0.004]
    segs = {}; q = PK.SEEDS[0]
    for name, p0, p1, v in (('to hover', A, H, 0.02), ('down', H, G, 0.01), ('lift', G, L, 0.015), ('carry 1', L, W, 0.02),
                            ('carry 2', W, Ph, 0.02), ('set down', Ph, P, 0.01), ('up', P, U, 0.015)):
        Q = PK.ik_line(K, p0, p1, R_G, q, step=0.002); segs[name] = (Q, v); q = Q[-1]
    q_A = segs['to hover'][0][0]
    trans = np.array([PK.SAFE + (q_A - PK.SAFE) * u for u in np.linspace(0, 1, 60)])
    for name, Q in [('SAFE->A', trans)] + [(k, v[0]) for k, v in segs.items()]:
        tz, lz = zip(*[lowest(K, qq) for qq in Q])
        print(f'  {name:9s}: {len(Q):3d} pts, fingertip lowest {min(tz) * 1000:+6.1f} mm, joint origins lowest {min(lz) * 1000:+6.1f} mm, '
              f'max j5 {math.degrees(np.abs(Q[:, 4]).max()):.1f} deg')
        if min(tz) < mat + min(0.007, tam - 0.001) or min(lz) < mat + 0.04:
            raise SystemExit(f'{name}: too close to the mat')
    print(f'plan OK: grasp TCP {np.round(G, 3)} (fingertips {zg * 1000:+.1f} mm, box top {top * 1000:+.1f}), hover fingertips '
          f'{(top + clear) * 1000:+.1f} mm, place TCP {np.round(P, 3)}')
    if dry:
        return
    os.makedirs(stills, exist_ok=True) if stills else None
    shot = (lambda nm: grab(os.path.join(stills, nm))) if stills else (lambda nm: None)
    rclpy.init(); arm_cli.sigterm_as_interrupt(); n = T.Tester(10, cmd_topic='/joint_states', fb_topic='/joint_states_single'); n.arm_only = True; rc = 0
    gp = n.create_publisher(Float32, '/gripper_cmd', 10)
    def gripper(w, secs):
        for _ in range(int(secs / 0.05)):
            gp.publish(Float32(data=float(w))); n.spin_for(0.05)
        return n.grip
    def stream(name, guard=False):
        Q, v = segs[name]; dt = 0.002 / v; t0 = time.time(); n.speed = 30
        while True:
            t = time.time() - t0
            if t > (len(Q) - 1) * dt + 0.8: break
            i = min(t / dt, len(Q) - 1); j = int(i); f = i - j; qc = Q[j] if j >= len(Q) - 1 else Q[j] * (1 - f) + Q[j + 1] * f
            n.send(qc); n.spin_for(0.01)
            if time.time() - n.t_fb > 0.3: raise T.Abort(f'{name}: feedback stale')
            n.check_status()
            if np.abs(n.q - qc).max() > LAG_TOL: raise T.Abort(f'{name}: joint error {math.degrees(np.abs(n.q - qc).max()):.1f} deg')
            if guard and np.linalg.norm(K.fk(n.q)[0] - K.fk(qc)[0]) > 0.004:
                raise T.Abort(f'{name}: TCP {np.linalg.norm(K.fk(n.q)[0] - K.fk(qc)[0]) * 1000:.1f} mm off its line (contact?)')
        n.log.append([time.time() - n.t0, *Q[-1], *n.q])          # n.pause() holds the last logged target
        n.speed = 10
    try:
        n.spin_for(1.5)
        if n.q is None: raise T.Abort('no joint feedback (dashboard REAL stack running?)')
        T.call_enable(n, True)
        if stage == 'hover':
            shot('t0_start.jpg'); n.move(PK.SAFE, 'SAFE', True); n.pause(0.5); n.move(q_A, 'A (inner, high)', True); n.pause(0.5)
            print('  gripper open:', gripper(fa('--open-w', 0.07), 1.5)); stream('to hover'); n.pause(1.0); shot('t1_hover.jpg')
            print('hovering above the box, gripper open: check the fingers straddle it, then run stage go')
        else:
            if np.abs(n.q - segs['down'][0][0]).max() > math.radians(2): raise T.Abort('not at the hover pose: run stage hover first')
            stream('down', guard=True); n.pause(0.5); shot('t2_at_grasp.jpg')
            g = gripper(0.0, 2.5); print(f'  closed: opening {None if g is None else round(g * 1000, 1)} mm (box {width * 1000:.0f})'); shot('t3_closed.jpg')
            if g is None or not (width - 0.015 < g < width + 0.006):
                gripper(0.07, 1.5); segs['back'] = (segs['down'][0][::-1], 0.01); stream('back')
                raise T.Abort(f'opening {None if g is None else round(g * 1000, 1)} mm does not match the box: released, back at hover')
            stream('lift'); n.pause(1.0); shot('t4_lifted.jpg')
            stream('carry 1'); stream('carry 2'); n.pause(0.5); shot('t5_over_place.jpg')
            stream('set down', guard=True); n.pause(0.5); gripper(0.07, 1.5); shot('t6_released.jpg')
            stream('up'); n.move(PK.SAFE, 'SAFE', True); n.pause(1.0); shot('t7_done.jpg')
            print('pick and place done: holding SAFE, motors stay enabled')
    except (T.Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM arrives as KeyboardInterrupt)
        rc = 2; print(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here(); shot('t_abort.jpg')
    finally:
        n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
