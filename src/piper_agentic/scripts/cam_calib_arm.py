#!/usr/bin/env python3
"""Webcam -> arm calibration with the arm as the target (2026-10-21). Arm moves!

The gripper (pointing straight down) visits known TCP positions in a safe box (fingertips >= 3 cm above the mounting
plate, |y| <= 0.08 m, x 0.18-0.34 m: clear of the mat and the objects on it); at each one a webcam frame is taken from
the dashboard's MJPEG stream (webcam_preview.py, http://127.0.0.1:8767/stream) with the measured joints. A frame
at the SAFE pose is the reference. Output -> ~/piper_agentic_logs/camcal_<time>/: ref.jpg, p<k>.jpg, poses.json (measured
joints, TCP and fingertip 3D in the arm base frame). The projection is fitted offline (cam_fit.py).
--tilted: second sweep (gripper 30 deg from vertical, TCP 0.15-0.23 m, |y| <= 0.12 m) so the fingertips are seen against
the light wall, not the black rails (the first sweep's low, vertical poses hid them). Fingertips = TCP + 0.038 m along the
gripper axis (finger mesh, piper_description: tips at gripper_base z 0.1358, TCP at 0.0976).
Driver contract = the dashboard's REAL stack: commands /joint_states (arm-only, speed in velocity[6]), feedback
/joint_states_single. Each move is a joint move at 10 % with the arm_joint_test_ros guards, checked beforehand for the
lowest fingertip / link along the joint-interpolated path. Usage: cam_calib_arm.py [--dry]
"""
import json, math, os, sys, time, urllib.request
import numpy as np
import rclpy
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_joint_test_ros as T
import arm_cli
import arm_pick_ros as PK
from piper_agentic import kinematics as S

STREAM = 'http://127.0.0.1:8767/stream'
XS, YS, ZS = (0.18, 0.26, 0.34), (-0.08, 0.08), (0.085, 0.105)      # TCP grid (fingertips >= 0.033 m above the plate)


def grab(n=4):
    """Latest JPEG from the MJPEG stream (skip a few frames so it is not stale)."""
    r = urllib.request.urlopen(STREAM, timeout=5); buf = b''; got = []
    while len(got) < n:
        buf += r.read(65536)
        while True:
            s = buf.find(b'\xff\xd8'); e = buf.find(b'\xff\xd9', s + 2)
            if s < 0 or e < 0:
                break
            got.append(buf[s:e + 2]); buf = buf[e + 2:]
    r.close(); return got[-1]


def main():
    arm_cli.strict_args(__doc__, (), ('--dry', '--tilted'))
    dry = '--dry' in sys.argv; K = S.kin(); R = Rot.from_euler('y', 180, degrees=True).as_matrix()
    plan, prev = [], PK.SAFE
    R30 = Rot.from_euler('y', 150, degrees=True).as_matrix()       # 30 deg from vertical (tips still the lowest point)
    if '--tilted' in sys.argv:   # sweep 2: gripper 30 deg from vertical, higher, wider: fingertips against the light wall
        grid = [(x, y, z, R30) for x in (0.18, 0.24, 0.30) for y in (-0.12, 0.0, 0.12) for z in (0.15, 0.19, 0.23)]
    else:
        grid = [(x, y, z, R) for x in XS for y in YS for z in ZS] + [(x, y, z, R30) for x in (0.20, 0.28) for y in YS for z in (0.16, 0.22)]
    for x, y, z, Rg in grid:
                try:
                    q = PK.ik_line(K, np.array([x, y, z]), np.array([x, y, z]), Rg, PK.SEEDS[0])[-1]
                except T.Abort:
                    print(f'  skip TCP ({x}, {y}, {z}): not reachable with that orientation'); continue
                path = np.array([prev + (q - prev) * u for u in np.linspace(0, 1, 40)])
                tip, link = PK.check_path(K, path, 0.0, f'to ({x}, {y}, {z})', tip_margin=0.025, link_margin=0.05)
                plan.append((np.array([x, y, z]), q)); prev = q
    P = np.array([p for p, _ in plan])
    assert len(plan) >= 8 and all(np.ptp(P[:, i]) > 0.05 for i in range(3)), 'too few / too flat calibration poses'
    print('  TCP poses:', [tuple(np.round(p, 2)) for p in P])
    print(f'{len(plan)} calibration poses planned (fingertips >= 2.5 cm above the plate along every move)')
    if dry:
        return
    out = os.path.join(T.OUTD, f"camcal_{time.strftime('%H%M%S')}"); os.makedirs(out)
    rclpy.init(); arm_cli.sigterm_as_interrupt(); n = T.Tester(10, cmd_topic='/joint_states', fb_topic='/joint_states_single'); n.arm_only = True; rc = 0; rec = []
    try:
        n.spin_for(1.5)
        if n.q is None:
            raise T.Abort('no joint feedback on /joint_states_single (dashboard REAL stack running?)')
        T.call_enable(n, True)
        n.move(PK.SAFE, 'SAFE', True); n.pause(1.5); open(os.path.join(out, 'ref.jpg'), 'wb').write(grab())
        for k, (p, q) in enumerate(plan):
            n.move(q, f'pose {k + 1}/{len(plan)} TCP {np.round(p, 3)}', True); n.pause(1.5)
            open(os.path.join(out, f'p{k}.jpg'), 'wb').write(grab())
            qm = n.q.copy(); pm, Rm = K.fk(qm)
            rec.append(dict(k=k, tcp_cmd=p.tolist(), q=qm.tolist(), tcp=pm.tolist(), tip=(pm + Rm @ np.array([0, 0, 0.038])).tolist()))
        n.move(PK.SAFE, 'SAFE', True); n.pause(1.0)
        print(f'calibration frames saved: {out}')
    except (T.Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM = KeyboardInterrupt)
        rc = 2; print(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here()
    finally:
        json.dump(dict(poses=rec, tip_offset=PK.TIP), open(os.path.join(out, 'poses.json'), 'w'), indent=1)
        n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
