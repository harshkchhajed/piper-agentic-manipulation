#!/usr/bin/env python3
"""Sim check (2026-10-21): does the arm follow a phone through the ARPose WebSocket bridge? No phone, no hardware.

Acts as the ARPose app: connects to the bridge (ws://localhost:<port>), sends {"position": {x, y, z, qx, qy, qz, qw},
"gripper": g} at 30 Hz - first `--hold` s at the centre, then a circle of `--radius` m in the y-z plane (period
`--period` s) for `--secs` s. Identity orientation = the bridge's default (gripper orientation of the zero pose).
Meanwhile reads the gripper pose from TF (base_link -> gripper_base, the IK's tip) and the target topic.
Reports: path length of the gripper vs the command, error to the commanded point (raw and lag-compensated).
PASS: gripper path >= 80 % of the commanded circle and lag-compensated mean error < 10 mm.
Works for the original ARBot bridge (publishes /target_pose) and the dashboard's (/target_pose_raw -> filter -> /target_pose).
Usage: arpose_follow_check.py [--port 8765] [--center 0.20,0,0.25] [--radius 0.04] [--period 8] [--secs 16] [--hold 4]
"""
import asyncio, json, math, sys, threading, time
import numpy as np
import rclpy
from rclpy.node import Node
import tf2_ros


def main():
    fa = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
    port, R, T, secs, hold = fa('--port', 8765), fa('--radius', 0.04), fa('--period', 8.0), fa('--secs', 16.0), fa('--hold', 4.0)
    c = np.array([float(v) for v in fa('--center', '0.20,0,0.25').split(',')])
    rclpy.init(); n = Node('arpose_follow_check'); buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
    sent, ee, t0 = [], [], time.time()

    def cmd(t):
        if t < hold:
            return c.copy()
        a = 2 * math.pi * (t - hold) / T
        return c + np.array([0.0, R * math.sin(a), R * (math.cos(a) - 1.0)])   # starts at the centre's top, no jump

    async def client():
        import websockets
        async with websockets.connect(f'ws://localhost:{port}') as ws:
            while (t := time.time() - t0) < hold + secs:
                p = cmd(t); sent.append([t, *p])
                await ws.send(json.dumps({'position': {'x': p[0], 'y': p[1], 'z': p[2], 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0},
                                          'gripper': 0.0}))
                await asyncio.sleep(1 / 30)

    def run_client():
        try:
            asyncio.run(client())
        except Exception as e:                                   # e.g. no bridge listening: reported as "too little data"
            print(f'WebSocket client: {type(e).__name__}: {e}', flush=True)
    th = threading.Thread(target=run_client, daemon=True)
    try:
        th.start()
        while th.is_alive():
            rclpy.spin_once(n, timeout_sec=0.02)
            try:
                tr = buf.lookup_transform('base_link', 'gripper_base', rclpy.time.Time())
                v = tr.transform.translation; ee.append([time.time() - t0, v.x, v.y, v.z])
            except tf2_ros.TransformException:
                pass
    except Exception as e:
        print(f'FAIL: {e}'); sys.exit(1)
    S, E = np.array(sent), np.array(ee)
    if len(S) < 10 or len(E) < 10:
        print(f'FAIL: too little data (sent {len(S)}, gripper samples {len(E)}) - bridge or TF not running?'); sys.exit(1)
    circ = E[:, 0] > hold + 1.0
    path_cmd = np.linalg.norm(np.diff(S[S[:, 0] > hold + 1.0, 1:], axis=0), axis=1).sum()
    path_ee = np.linalg.norm(np.diff(E[circ, 1:], axis=0), axis=1).sum()
    best = (0.0, 1e9)
    for L in np.arange(0, 1.0, 0.02):
        ref = np.array([np.interp(E[circ, 0] - L, S[:, 0], S[:, k]) for k in (1, 2, 3)]).T
        e = np.linalg.norm(E[circ, 1:] - ref, axis=1).mean()
        if e < best[1]:
            best = (L, e)
    raw = np.linalg.norm(E[circ, 1:] - np.array([np.interp(E[circ, 0], S[:, 0], S[:, k]) for k in (1, 2, 3)]).T, axis=1)
    at_c = np.linalg.norm(E[(E[:, 0] > hold - 0.5) & (E[:, 0] < hold), 1:] - c, axis=1)
    ok = path_ee >= 0.8 * path_cmd and best[1] < 0.010
    print(f"sent {len(S)} poses, gripper samples {len(E)} | at the centre: error {at_c.mean() * 1000 if len(at_c) else float('nan'):.1f} mm | "
          f"circle: commanded path {path_cmd * 1000:.0f} mm, gripper path {path_ee * 1000:.0f} mm | error raw mean {raw.mean() * 1000:.1f} "
          f"p95 {np.percentile(raw, 95) * 1000:.1f} mm, lag {best[0] * 1000:.0f} ms -> mean {best[1] * 1000:.1f} mm | {'PASS' if ok else 'FAIL'}")
    n.destroy_node(); rclpy.shutdown(); sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
