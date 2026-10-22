"""Orientation maths: roll/pitch/yaw readout and the ARPose roll<->yaw swap. Software only."""
import math

import pytest

from piper_dashboard.ros_io import _rpy_deg
from piper_teleop_bridge.websocket_bridge_node4 import _qmul, _swap_roll_yaw

N = math.hypot(0.675, 0.738)
HOME = (0.0, 0.675 / N, 0.0, 0.738 / N)   # the bridge's default orientation


def rot(axis, deg):
    h = math.radians(deg) / 2
    return tuple(a * math.sin(h) for a in axis) + (math.cos(h),)


def inv(q):
    return (-q[0], -q[1], -q[2], q[3])


def delta(q):
    """World-frame rotation of q relative to HOME as a rotation vector (deg)."""
    d = _qmul(q, inv(HOME))
    if d[3] < 0:
        d = tuple(-v for v in d)
    s = math.sqrt(sum(v * v for v in d[:3]))
    ang = 2 * math.atan2(s, d[3])
    return [math.degrees(ang) * v / s for v in d[:3]] if s > 1e-12 else [0.0, 0.0, 0.0]


def test_rpy_identity_and_home():
    assert _rpy_deg((0, 0, 0, 1)) == pytest.approx([0, 0, 0], abs=1e-9)
    r = _rpy_deg(HOME)
    assert r[1] == pytest.approx(85.0, abs=0.3) and abs(r[0]) < 1e-6 and abs(r[2]) < 1e-6   # tool pitch at home


@pytest.mark.parametrize("axis,idx,deg", [((1, 0, 0), 0, 25), ((0, 1, 0), 1, -30), ((0, 0, 1), 2, 40)])
def test_rpy_single_axis(axis, idx, deg):
    r = _rpy_deg(rot(axis, deg))
    assert r[idx] == pytest.approx(deg, abs=1e-6) and sum(abs(v) for i, v in enumerate(r) if i != idx) < 1e-6


def test_swap_identity_keeps_home():
    assert delta(_swap_roll_yaw(HOME, HOME, [1, 1, 1])) == pytest.approx([0, 0, 0], abs=1e-6)


@pytest.mark.parametrize("axis,expect", [((1, 0, 0), [0, 0, 30]),     # app roll  -> gripper yaw
                                         ((0, 0, 1), [30, 0, 0]),     # app yaw   -> gripper roll
                                         ((0, 1, 0), [0, 30, 0])])    # pitch unchanged
def test_swap_moves_rotation_between_axes(axis, expect):
    out = delta(_swap_roll_yaw(_qmul(rot(axis, 30), HOME), HOME, [1, 1, 1]))
    assert out == pytest.approx(expect, abs=1e-6)


def test_swap_signs_flip_one_axis():
    out = delta(_swap_roll_yaw(_qmul(rot((1, 0, 0), 30), HOME), HOME, [1, 1, -1]))
    assert out == pytest.approx([0, 0, -30], abs=1e-6)


def test_swap_output_is_a_unit_quaternion():
    for q in (rot((1, 2, 3), 70), rot((0.2, -1, 0.5), 170)):
        o = _swap_roll_yaw(_qmul(q, HOME), HOME, [1, 1, 1])
        assert math.sqrt(sum(v * v for v in o)) == pytest.approx(1.0, abs=1e-9)
