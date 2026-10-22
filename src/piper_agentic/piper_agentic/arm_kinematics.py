"""PiPER arm kinematics from the URDF: FK, geometric Jacobian and manipulability measures.

Pure numpy (no KDL), so it runs in any node or offline harness. The chain is read from the robot's own
URDF (root -> tip), so link offsets match the simulated / real robot exactly.

Manipulability (Jacobian expressed in the root frame, angular rows scaled by a characteristic length L
so metres and radians are comparable):
    kappa_inv   = sigma_min / sigma_max            in [0,1], scale-free distance-to-singularity
    yoshikawa   = prod(sigma)                      volume measure (L-scaled)
    w_trans     = sqrt(det(Jv Jv^T))              translational manipulability
    w_rot       = sqrt(det(Jw Jw^T))              rotational manipulability
    jl_margin   = min_i  min(q_i-lo_i, hi_i-q_i) / ((hi_i-lo_i)/2)    in [0,1]
"""
import math
import xml.etree.ElementTree as ET
import numpy as np


def _rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, a):
    x, y, z = axis; c, s = math.cos(a), math.sin(a); C = 1 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def rot_to_quat(R):
    """Rotation matrix -> (x, y, z, w)."""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2; w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s; y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s; x = 0.25 * s; y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s; y = 0.25 * s; z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s; y = (R[1, 2] + R[2, 1]) / s; z = 0.25 * s
    q = np.array([x, y, z, w]); return q / np.linalg.norm(q)


def quat_to_rot(q):
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rot_error(R_cur, R_des):
    """Orientation error as a rotation vector (axis * angle) in the root frame: R_des = exp([e]) R_cur."""
    Re = R_des @ R_cur.T
    c = max(-1.0, min(1.0, (np.trace(Re) - 1) / 2)); a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    if abs(math.pi - a) < 1e-6:                               # 180 deg: axis from the symmetric part
        B = (Re + np.eye(3)) / 2; k = int(np.argmax(np.diag(B))); ax = B[:, k] / math.sqrt(max(B[k, k], 1e-12))
        return ax * a
    return v / (2 * math.sin(a)) * a


class ArmKinematics:
    def __init__(self, urdf_xml, root='piper_base_link', tip='gripper_base', L=0.3, tool=None):
        robot = ET.fromstring(urdf_xml)
        joints = {}
        for j in robot.findall('joint'):
            child = j.find('child').get('link'); parent = j.find('parent').get('link')
            o = j.find('origin'); xyz = [0.0, 0.0, 0.0]; rpy = [0.0, 0.0, 0.0]
            if o is not None:
                xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]; rpy = [float(v) for v in o.get('rpy', '0 0 0').split()]
            ax = j.find('axis'); axis = [float(v) for v in ax.get('xyz').split()] if ax is not None else [0.0, 0.0, 1.0]
            lim = j.find('limit')
            joints[child] = dict(name=j.get('name'), type=j.get('type'), parent=parent, xyz=np.array(xyz),
                                 R=_rpy_to_R(*rpy), axis=(np.array(axis) / np.linalg.norm(axis)) if np.linalg.norm(axis) > 0 else np.array([0.0, 0.0, 1.0]),
                                 lo=float(lim.get('lower')) if lim is not None and lim.get('lower') else -math.pi,
                                 hi=float(lim.get('upper')) if lim is not None and lim.get('upper') else math.pi)
        chain, link = [], tip
        while link != root:
            if link not in joints:
                raise ValueError(f"no joint path from {root} to {tip} (stuck at {link})")
            chain.append(joints[link]); link = joints[link]['parent']
        self.chain = chain[::-1]
        self.active = [j for j in self.chain if j['type'] in ('revolute', 'continuous')]
        self.names = [j['name'] for j in self.active]
        self.lo = np.array([j['lo'] for j in self.active]); self.hi = np.array([j['hi'] for j in self.active])
        self.n = len(self.active); self.L = L
        self.tool = np.zeros(3) if tool is None else np.asarray(tool, float)   # tool point in the tip frame (TCP)

    def fk(self, q, with_frames=False):
        T_R, T_p = np.eye(3), np.zeros(3); frames = []; k = 0
        for j in self.chain:
            T_p = T_p + T_R @ j['xyz']; T_R = T_R @ j['R']
            if j['type'] in ('revolute', 'continuous'):
                frames.append((T_R @ j['axis'], T_p.copy()))          # joint axis + origin in root frame
                T_R = T_R @ _axis_angle(j['axis'], q[k]); k += 1
        T_p = T_p + T_R @ self.tool                                         # TCP; the Jacobian follows (built from fk)
        return (T_p, T_R, frames) if with_frames else (T_p, T_R)

    def jacobian(self, q):
        p, R, frames = self.fk(q, with_frames=True)
        J = np.zeros((6, self.n))
        for i, (z, o) in enumerate(frames):
            J[:3, i] = np.cross(z, p - o); J[3:, i] = z
        return J, p, R

    def manipulability(self, q, J=None):
        if J is None:
            J, _, _ = self.jacobian(q)
        Js = J.copy(); Js[3:] *= self.L
        s = np.linalg.svd(Js, compute_uv=False)
        Jv, Jw = J[:3], J[3:]
        half = (self.hi - self.lo) / 2
        jl = float(np.min(np.minimum(q - self.lo, self.hi - q) / half))
        return dict(kappa_inv=float(s[-1] / s[0]), yoshikawa=float(np.prod(s)), sigma_min=float(s[-1]),
                    w_trans=float(math.sqrt(max(0.0, np.linalg.det(Jv @ Jv.T)))),
                    w_rot=float(math.sqrt(max(0.0, np.linalg.det(Jw @ Jw.T)))), jl_margin=jl)
