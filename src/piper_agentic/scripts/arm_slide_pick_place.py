#!/usr/bin/env python3
"""Side-slide pick of an upright box beyond the straight-down hover reach (2026-10-21, sorting task). Arm moves!

Gripper straight down ("pitch 0"), fingers closing along base x (--yaw 90) across the box's thin side. The open gripper is
lowered at S beside the box's end (reachable), slides along y at grasp height so the fingers straddle the box, closes,
then moves inward while rising (the box leaves the mat as the reach allows), carries above the place point, sets it down,
opens, rises. Stages: approach (SAFE -> A -> open -> line down to S, hold) | go (S -> G slide 1 cm/s with line guard ->
close + opening check -> M -> place). Every line is IK-checked before anything moves (pitch 0, j5 margin flag).
Usage: arm_slide_pick_place.py approach|go --s "x,y" --g "x,y" --m "x,y,ztcp" --place "x,y" --tip-z -0.0075
       [--a "x,y,ztcp"] [--width 0.022] [--yaw 90] [--j5-margin 6] [--stills DIR] [--dry]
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


def main():
    arm_cli.strict_args(__doc__, ('--s', '--g', '--m', '--place', '--tip-z', '--a', '--width', '--yaw', '--j5-margin', '--stills'), ('--dry',),
                        ('--s', '--g', '--m', '--place', '--tip-z'), stage=('approach', 'go'))
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    v3 = lambda k, d: np.array([float(c) for c in fa(k, d).split(',')])
    stage = sys.argv[1] if len(sys.argv) > 1 else ''
    assert stage in ('approach', 'go'), __doc__
    tz = fa('--tip-z', -0.0075); zt = tz + TIP
    s, g, m, pl, a = v3('--s', '0.415,-0.11'), v3('--g', '0.415,-0.185'), v3('--m', '0.36,-0.06,0.06'), v3('--place', '0.36,0.025'), v3('--a', '0.35,-0.11,0.07')
    width, stills, dry = fa('--width', 0.022), fa('--stills', ''), '--dry' in sys.argv
    PK.MARGIN[4] = math.radians(fa('--j5-margin', 10.0)); assert PK.MARGIN[4] >= math.radians(6) and -0.0175 + 0.005 <= tz <= 0.02
    R = Rot.from_euler('z', fa('--yaw', 90.0), degrees=True).as_matrix() @ Rot.from_euler('y', 180, degrees=True).as_matrix()
    K = S.kin(); P = np.r_[pl, zt + 0.001]; Ph = np.r_[pl, m[2]]; U = P + [0, 0, 0.03]
    pts = {'down': (a, np.r_[s, zt], 0.02), 'slide': (np.r_[s, zt], np.r_[g, zt], 0.01), 'out': (np.r_[g, zt], m, 0.01),
           'carry': (m, Ph, 0.02), 'set down': (Ph, P, 0.01), 'up': (P, U, 0.015)}
    segs = {}; q = PK.SEEDS[0]
    for nm, (p0, p1, v) in pts.items():
        Q = PK.ik_line(K, p0, p1, R, q, step=0.002); segs[nm] = (Q, v); q = Q[-1]
        low = min((lambda p, Rm: (p + Rm @ [0, 0, TIP])[2])(*K.fk(qq)) for qq in Q)
        print(f'  {nm:8s}: {len(Q):3d} pts, fingertip lowest {low * 1000:+.1f} mm, max j5 {math.degrees(np.abs(Q[:, 4]).max()):.1f} deg')
        assert low >= -0.0175 + 0.005, f'{nm}: too low'
    q_A = segs['down'][0][0]
    print(f'plan OK: S {s}, grasp {g} at fingertips {tz * 1000:+.1f} mm, out to {m}, place {pl}')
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
    def stream(nm, guard=False, Q=None, v=None):
        Q, v = (Q, v) if Q is not None else segs[nm]; dt = 0.002 / v; t0 = time.time(); n.speed = 30
        while True:
            t = time.time() - t0
            if t > (len(Q) - 1) * dt + 0.8: break
            i = min(t / dt, len(Q) - 1); j = int(i); f = i - j; qc = Q[j] if j >= len(Q) - 1 else Q[j] * (1 - f) + Q[j + 1] * f
            n.send(qc); n.spin_for(0.01)
            if time.time() - n.t_fb > 0.3: raise T.Abort(f'{nm}: feedback stale')
            n.check_status()
            if np.abs(n.q - qc).max() > LAG_TOL: raise T.Abort(f'{nm}: joint error {math.degrees(np.abs(n.q - qc).max()):.1f} deg')
            if guard and np.linalg.norm(K.fk(n.q)[0] - K.fk(qc)[0]) > 0.004:
                raise T.Abort(f'{nm}: TCP {np.linalg.norm(K.fk(n.q)[0] - K.fk(qc)[0]) * 1000:.1f} mm off its line (contact?)')
        n.log.append([time.time() - n.t0, *Q[-1], *n.q]); n.speed = 10
    try:
        n.spin_for(1.5)
        if n.q is None: raise T.Abort('no joint feedback')
        T.call_enable(n, True)
        if stage == 'approach':
            n.move(PK.SAFE, 'SAFE', True); n.pause(0.5); n.move(q_A, 'A', True); n.pause(0.5)
            print('  gripper open:', gripper(0.07, 1.5)); stream('down', guard=True); n.pause(0.5); shot('s1_beside.jpg')
            print('at S beside the box, gripper open: check, then run stage go')
        else:
            if np.abs(n.q - segs['slide'][0][0]).max() > math.radians(2): raise T.Abort('not at S: run stage approach first')
            stream('slide', guard=True); n.pause(0.5); shot('s2_straddle.jpg')
            w = gripper(0.0, 2.5); print(f'  closed: opening {None if w is None else round(w * 1000, 1)} mm (box {width * 1000:.0f})'); shot('s3_closed.jpg')
            if w is None or not (width - 0.012 < w < width + 0.008):
                gripper(0.07, 1.5); stream('back', Q=segs['slide'][0][::-1], v=0.01)
                raise T.Abort(f'opening {None if w is None else round(w * 1000, 1)} mm does not match: released, back at S')
            stream('out'); n.pause(0.5); shot('s4_out.jpg'); stream('carry'); stream('set down', guard=True); n.pause(0.5)
            gripper(0.07, 1.5); shot('s5_released.jpg'); stream('up'); n.move(PK.SAFE, 'SAFE', True); n.pause(1.0); shot('s6_done.jpg')
            print('done: holding SAFE, motors stay enabled')
    except (T.Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM arrives as KeyboardInterrupt)
        rc = 2; print(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here(); shot('s_abort.jpg')
    finally:
        n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
