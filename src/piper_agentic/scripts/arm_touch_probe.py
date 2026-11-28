#!/usr/bin/env python3
"""Guarded touch probe (2026-10-21, user: "go with touch probing, with caution"). Arm moves and TOUCHES surfaces!

The closed gripper, pointing straight down, probes a list of (x, y) points (arm base frame, m): at each it hovers at
--z-start (fingertip height, relative to the mounting plate), descends at --v until it touches or reaches --z-min, and
goes back up to the hover height before moving on (all travel happens at the hover height).
Fingertip = TCP + 0.038 m along the gripper axis (finger mesh). Contact = any of
  * the measured fingertip (forward kinematics of the encoders, 200 Hz) lags the commanded one by > LAG_MM, 3 samples;
  * backup: j2 AND j3 effort (0.3 s mean) both RISE above their configuration trend (linear in fingertip height, fitted on
    the 0.5-3 s free descent) by max(RISE, 5 MAD): a surface carrying part of the arm's weight unloads both gravity joints.
    A flat baseline gave false triggers mid-air (14:16, 7 of 19); the trend model replayed on both logs gives none. Before:
    probe 1 (14:05) to give no false trigger in free descent; the effort wanders ~0.15, so a level detector cannot be tighter.
    Hover >= 3 s of descent above any surface (baseline). Lag is primary: rigid tops stop the fingertip at once.
  * combined: lag > 1.2 mm while both j2 and j3 efforts are > 0.10 above their level (rigid tops, earlier trigger).
Reported: the fingertip at the trigger, and the surface = last point where the effort was inside half its band (on a
soft surface the probe presses in before the trigger).
On contact: hold the measured pose, wait 0.3 s, go back up the same line at 1 cm/s. Lateral fingertip error > 5 mm,
stale feedback, arm error / limit flag -> abort (hold). Driver = the dashboard REAL stack (/joint_states arm-only,
/joint_states_single). Usage: arm_touch_probe.py --points "0.25,-0.15;0.27,0" [--z-start 0.035] [--z-min -0.04]
[--v 0.004] [--ignore-above 0.005] [--tilt 30] [--j5-margin 6] [--dry]
--tilt: gripper leaned toward +x by this angle (deg) for points beyond the straight-down reach; the fingertip still
descends vertically through (x, y).   -> ~/piper_agentic_logs/probe_<time>.csv (all samples) + _summary.txt
--ignore-above: effort-only triggers above this fingertip height are ignored (no surface can be there); lag still counts.
"""
import csv, math, os, sys, time
import numpy as np
import rclpy
from std_msgs.msg import Float32
from scipy.spatial.transform import Rotation as Rot
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arm_joint_test_ros as T
import arm_cli
import arm_pick_ros as PK
from piper_agentic import kinematics as S

TIP, LAG_MM, EFF_ABS, B0, B1 = 0.038, 2.0, 0.10, 0.5, 3.0
IGNORE_ABOVE = 1.0
RISE = np.array([0.12, 0.10])   # min j2 / j3 effort rise above the trend (14:10 real contacts: +0.26..0.66 / +0.22..0.48)
R_DOWN = Rot.from_euler('y', 180, degrees=True).as_matrix()


def plan_point(K, x, y, z0, zmin, prev_q, tilt=0.0):
    R = Rot.from_euler('y', 180 - tilt, degrees=True).as_matrix()   # tilt > 0: fingertip leans toward +x (longer reach)
    ax = R @ np.array([0, 0, 1.0])
    tcp = lambda zt: np.array([x, y, zt]) - TIP * ax                  # the FINGERTIP descends vertically through (x, y)
    Q = PK.ik_line(K, tcp(z0), tcp(zmin), R, PK.SEEDS[0], step=0.001)
    trans = np.array([prev_q + (Q[0] - prev_q) * u for u in np.linspace(0, 1, 60)])
    dip = min((lambda p, Rm: (p + Rm @ [0, 0, TIP])[2])(*K.fk(q)) for q in trans)
    return Q, dip


def descend(n, K, Q, v, eff, rows, tag):
    tipz = lambda q: (lambda p, Rm: p + Rm @ [0, 0, TIP])(*K.fk(q))
    n.speed = 20; dt = 0.001 / v; t0 = time.time(); hits = 0; hist = []; i = 0; res = None
    while True:
        t = time.time() - t0; i = min(int(t / dt), len(Q) - 1); qc = Q[i]
        n.send(qc); n.spin_for(0.005)
        if time.time() - n.t_fb > 0.3:
            raise T.Abort('joint feedback stale')
        n.check_status()
        pm, pc = tipz(n.q), tipz(qc); lag = (pm[2] - pc[2]) * 1000; lat = np.hypot(*(pm[:2] - pc[:2])) * 1000
        e = eff.get('e')
        if lat > 5.0:
            raise T.Abort(f'{tag}: fingertip {lat:.1f} mm off the vertical line')
        if e is not None:
            hist.append((t, pm[2], e[1], e[2]))
        rows.append([tag, t, pc[2], pm[2], lag, lat, *(e if e is not None else [np.nan] * 6)])
        H = np.array(hist) if hist else np.zeros((0, 4)); dev = -1.0; both_up = False
        if len(H) > 100 and H[-1, 0] > B1:            # effort vs its configuration TREND (linear in fingertip height, fitted
            if eff.get('tag') != tag:                 # on the 0.5-3 s free descent): a contact unloads both j2 and j3
                bw = H[(H[:, 0] > B0) & (H[:, 0] < B1)]; k = max(1, int(0.3 / max(np.median(np.diff(bw[:, 0])), 1e-3)))
                smb = np.array([bw[max(0, j - k):j + 1, 2:4].mean(0) for j in range(len(bw))])
                eff['c'] = [np.polyfit(bw[:, 1], smb[:, i], 1) for i in range(2)]
                resb = np.c_[[smb[:, i] - np.polyval(eff['c'][i], bw[:, 1]) for i in range(2)]].T
                eff['thr'] = np.maximum(RISE, 5 * 1.4826 * np.median(np.abs(resb), 0)); eff['k'] = k; eff['tag'] = tag
            sm = H[-eff['k']:, 2:4].mean(0); zc = H[-1, 1]
            r = np.array([sm[i] - np.polyval(eff['c'][i], zc) for i in range(2)])
            dev = float(np.min(r - eff['thr'])); both_up = bool(np.all(r > 0.10))
        eff_ok = pm[2] <= IGNORE_ABOVE                 # effort-only triggers above any plausible surface are noise (14:22: 7 of 26)
        hits = hits + 1 if (lag > LAG_MM or (eff_ok and (dev > 0 or (lag > 1.2 and both_up)))) else 0
        if hits >= 3:
            qh = n.q.copy()
            for _ in range(10):
                n.send(qh); n.spin_for(0.02)
            z_trig = float(tipz(qh)[2]); res = dict(surface=z_trig, trigger=z_trig, lag=lag, by='lag' if lag > LAG_MM else 'effort')
            if len(H) > 100 and 'c' in eff:                           # onset: last point with both residuals < 0.05
                k = eff['k']; sm = np.array([H[max(0, j - k):j + 1, 2:4].mean(0) for j in range(len(H))])
                r = np.c_[[sm[:, i] - np.polyval(eff['c'][i], H[:, 1]) for i in range(2)]].T
                quiet = np.nonzero((H[:, 0] > B0) & np.any(r < 0.05, axis=1))[0]
                if len(quiet): res['surface'] = float(H[quiet[-1], 1])
            n.spin_for(0.3); break
        if i == len(Q) - 1 and t > (len(Q) - 1) * dt + 1.0:
            break
    up = Q[:i + 1][::-1]; tu0 = time.time(); dtu = 0.001 / 0.01            # back up the same line at 1 cm/s
    while time.time() - tu0 < len(up) * dtu + 0.5:
        n.send(up[min(int((time.time() - tu0) / dtu), len(up) - 1)]); n.spin_for(0.01)
    n.speed = 10
    return res


def main():
    arm_cli.strict_args(__doc__, ('--points', '--z-start', '--z-min', '--v', '--ignore-above', '--tilt', '--j5-margin'), ('--dry',), ('--points',))
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    pts = [tuple(float(c) for c in p.split(',')) for p in fa('--points', '0.25,-0.15').split(';')]
    z0, zmin, v = fa('--z-start', 0.035), fa('--z-min', -0.04), fa('--v', 0.004)
    global IGNORE_ABOVE; IGNORE_ABOVE = fa('--ignore-above', 1.0)   # m: effort-only triggers above this height are ignored
    PK.MARGIN[4] = math.radians(fa('--j5-margin', 10.0))           # j5 binds the straight-down reach; runtime guard stops at 5
    assert PK.MARGIN[4] >= math.radians(6), 'j5 plan margin must stay >= 6 deg (the runtime guard aborts within 5 deg)'
    assert all(0.15 <= x <= 0.46 and abs(y) <= 0.30 and math.hypot(x, y) <= 0.47 for x, y in pts) and -0.20 <= zmin < z0 <= 0.10 and 0.001 <= v <= 0.005, 'inputs out of range'
    K = S.kin(); plans = []; prev = PK.SAFE
    for x, y in pts:
        Q, dip = plan_point(K, x, y, z0, zmin, prev, fa('--tilt', 0.0))
        assert dip >= z0 - 0.008 or prev is PK.SAFE, f'travel to ({x}, {y}) dips to fingertip {dip:.3f} m'
        plans.append(Q); prev = Q[0]
    print(f'{len(pts)} probe points, hover fingertip {z0:+.3f} m, descend to <= {zmin:+.3f} m at {v * 1000:.0f} mm/s')
    if '--dry' in sys.argv:
        print('dry run: plan OK, nothing sent'); return
    rclpy.init(); arm_cli.sigterm_as_interrupt(); n = T.Tester(10, cmd_topic='/joint_states', fb_topic='/joint_states_single'); n.arm_only = True; rc = 0
    grip = n.create_publisher(Float32, '/gripper_cmd', 10); eff = {}
    n.create_subscription(T.JointState, '/joint_states_single', lambda m: eff.update(e=np.array(m.effort[:6]) if len(m.effort) >= 6 else None), 10)
    stamp = time.strftime('%H%M%S'); out = os.path.join(T.OUTD, f'probe_{stamp}'); rows = []; results = []
    try:
        n.spin_for(1.5)
        if n.q is None:
            raise T.Abort('no joint feedback on /joint_states_single (dashboard REAL stack running?)')
        T.call_enable(n, True)
        if np.abs(n.q - plans[0][0]).max() > math.radians(3):
            n.move(PK.SAFE, 'SAFE', True); n.pause(0.5)
        for _ in range(30):
            grip.publish(Float32(data=0.0)); n.spin_for(0.05)
        for (x, y), Q in zip(pts, plans):
            n.move(Q[0], f'hover ({x:.3f}, {y:.3f})', True); n.pause(0.4)
            r = descend(n, K, Q, v, eff, rows, f'{x:.3f},{y:.3f}')
            line = (f'({x:.3f}, {y:+.3f}): ' + (f"surface {r['surface'] * 1000:+6.1f} mm (trigger by {r['by']} at {r['trigger'] * 1000:+6.1f}, "
                    f"pressed {(r['surface'] - r['trigger']) * 1000:.1f} mm)" if r else f'no contact down to {zmin * 1000:+.0f} mm'))
            print(line, flush=True); results.append(line)
        print('probes done: hovering, motors stay enabled')
    except (T.Abort, KeyboardInterrupt, Exception) as e:     # any failure: hold the pose (SIGTERM arrives as KeyboardInterrupt)
        rc = 2; print(f'ABORT: {e} -> holding the measured pose, motors stay ENABLED'); n.hold_here()
    finally:
        with open(out + '.csv', 'w', newline='') as fh:
            w = csv.writer(fh); w.writerow(['point', 't', 'tip_cmd_z', 'tip_meas_z', 'lag_mm', 'lateral_mm', 'e1', 'e2', 'e3', 'e4', 'e5', 'e6']); w.writerows(rows)
        open(out + '_summary.txt', 'w').write('\n'.join(results) + '\n')
        print(f'log {out}.csv'); n.destroy_node(); rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
