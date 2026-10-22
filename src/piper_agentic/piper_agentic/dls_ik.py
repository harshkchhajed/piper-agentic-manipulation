"""Damped-least-squares IK, as used by the pick scripts (copied unchanged from the original
development workspace's offline planner)."""
import numpy as np
from piper_agentic.arm_kinematics import rot_error


def solve(K, p, R, q0, lo, hi, iters=40, w=0.3):
    """DLS IK; w = orientation weight (corridor 0.3; plan_floor uses the live IK's 0.03)."""
    q = q0.copy()
    for _ in range(iters):
        J, pc, Rc = K.jacobian(q); e = np.concatenate([p - pc, w * rot_error(Rc, R)])
        Js = J.copy(); Js[3:] *= w
        q = np.clip(q + np.clip(Js.T @ np.linalg.solve(Js @ Js.T + 1e-4 * np.eye(6), e), -0.25, 0.25), lo, hi)
        if np.linalg.norm(e) < 2e-4:
            break
    pc, Rc = K.fk(q)
    return q, np.linalg.norm(p - pc), np.linalg.norm(rot_error(Rc, R))
