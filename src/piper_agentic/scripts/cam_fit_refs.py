#!/usr/bin/env python3
"""Webcam pinhole model from fingertip references (2026-10-21, the chalk-box retry; no hardware needed).

Input CSV x,y,z,u,v: fingertip position (arm base frame, m; forward kinematics of the measured joints, fingertip = TCP +
0.038 m) and its pixel in the 960x540 preview (read by eye from zoomed frames: cam_ref_grab.py). Fits f + camera pose with
the principal point fixed at the image centre, prints residuals and leave-one-out errors (trust it when LOO < ~2 px), then
back-projects pixels onto horizontal planes: depth (base x) is the weak axis, so give several candidate heights and let
touch decide. Usage: cam_fit_refs.py cam_refs_2026-10-21.csv [--px "u,v;u,v"] [--z "0.0025,0.0115"] [--save cam.npy]
"""
import sys
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

W, H = 960, 540


def proj(p, X):
    C = (Rot.from_rotvec(p[1:4]).as_matrix() @ X.T).T + p[4:7]
    return np.c_[W / 2 + p[0] * C[:, 0] / C[:, 2], H / 2 + p[0] * C[:, 1] / C[:, 2]]


def fit(P, U, p0=None):
    Rc = np.array([[0, 1, 0], [0, 0, -1], [-1, 0, 0.]])          # camera in front of the arm, looking back along -x
    starts = [p0] if p0 is not None else [np.r_[f, Rot.from_matrix(Rc).as_rotvec(), -Rc @ [cx, 0, 0.45]]
                                          for f in (500, 700, 900, 1200) for cx in (1.2, 1.6, 2.0)]
    return min((least_squares(lambda p: (proj(p, P) - U).ravel(), s) for s in starts), key=lambda r: r.cost).x


def main():
    fa = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
    A = np.loadtxt(sys.argv[1], delimiter=',', skiprows=1); P, U = A[:, :3], A[:, 3:5]
    p = fit(P, U); res = proj(p, P) - U; R = Rot.from_rotvec(p[1:4]).as_matrix(); cam = -R.T @ p[4:7]
    loo = [np.linalg.norm(proj(fit(P[np.arange(len(P)) != i], U[np.arange(len(P)) != i], p), P[i:i + 1]) - U[i]) for i in range(len(P))]
    print(f'f {p[0]:.0f} px, camera at {np.round(cam, 3)} m, RMS {np.sqrt((res ** 2).mean()):.2f} px, LOO median {np.median(loo):.1f} max {max(loo):.1f} px')
    if '--save' in sys.argv:
        np.save(fa('--save', ''), p)
    for uv in [tuple(float(c) for c in s.split(',')) for s in fa('--px', '').split(';') if s]:
        for z in [float(c) for c in fa('--z', '0.0').split(',')]:
            d = R.T @ np.array([(uv[0] - W / 2) / p[0], (uv[1] - H / 2) / p[0], 1.0]); X = cam + (z - cam[2]) / d[2] * d
            print(f'  pixel {uv} on plane z {z * 1000:+.1f} mm -> x {X[0]:.3f}, y {X[1]:.3f}')


if __name__ == '__main__':
    main()
