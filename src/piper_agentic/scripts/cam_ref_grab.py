#!/usr/bin/env python3
"""Webcam frames (~4 Hz) stamped with the measured joints (2026-10-21): the fingertip pixel in a frame + its forward
kinematics = a camera reference (cam_fit_refs.py). Reads the preview stream (webcam_preview.py or sync_record.py,
port 8767) and /joint_states_single. -> <dir>/f<n>.jpg + <dir>/index.json. Usage: cam_ref_grab.py [dir]; stop: touch <dir>/STOP
"""
import json, os, sys, threading, time, urllib.request
import rclpy
from sensor_msgs.msg import JointState
D = sys.argv[1] if len(sys.argv) > 1 else 'cam_frames'; os.makedirs(D, exist_ok=True); st = {}
rclpy.init(); n = rclpy.create_node('qgrab')
n.create_subscription(JointState, '/joint_states_single', lambda m: st.update(q=list(m.position[:6]), t=time.time()), 10)
threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
r = urllib.request.urlopen('http://127.0.0.1:8767/stream', timeout=5); buf = b''; idx = []; last = 0; k = 0
while not os.path.exists(os.path.join(D, 'STOP')):
    buf += r.read(32768)
    while True:
        s = buf.find(b'\xff\xd8'); e = buf.find(b'\xff\xd9', s + 2)
        if s < 0 or e < 0: break
        jpg = buf[s:e + 2]; buf = buf[e + 2:]
        if time.time() - last > 0.25 and 'q' in st:
            last = time.time(); open(os.path.join(D, f'f{k}.jpg'), 'wb').write(jpg); idx.append(dict(k=k, t=last, q=st['q'])); k += 1
            if k % 20 == 0: json.dump(idx, open(os.path.join(D, 'index.json'), 'w'))
json.dump(idx, open(os.path.join(D, 'index.json'), 'w')); print('frames', k)
