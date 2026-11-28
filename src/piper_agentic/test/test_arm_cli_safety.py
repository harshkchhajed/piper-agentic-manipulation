"""Fail-closed command line of the arm scripts (no hardware: the ROS/hardware layer is mocked or never reached)."""
import importlib
import os
import sys
import types
from unittest import mock

import pytest

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts')
sys.path.insert(0, SCRIPTS)

try:
    import rclpy  # noqa: F401
except ImportError:                                   # no ROS: minimal stubs so the scripts import
    rcl = types.ModuleType('rclpy'); node = types.ModuleType('rclpy.node'); node.Node = type('Node', (), {})
    sm = types.ModuleType('sensor_msgs'); sm.msg = types.ModuleType('sensor_msgs.msg'); sm.msg.JointState = type('JointState', (), {})
    st = types.ModuleType('std_msgs'); st.msg = types.ModuleType('std_msgs.msg'); st.msg.Float32 = type('Float32', (), {})
    rcl.node = node
    sys.modules.update({'rclpy': rcl, 'rclpy.node': node, 'sensor_msgs': sm, 'sensor_msgs.msg': sm.msg,
                        'std_msgs': st, 'std_msgs.msg': st.msg})

import arm_cli  # noqa: E402

GOOD = {
    'arm_topdown_pick_place': ['hover', '--x', '0.362', '--y', '0.207', '--top', '0.0045', '--mat-z', '-0.0175',
                               '--place-x', '0.337', '--place-y', '-0.13', '--j5-margin', '6'],
    'arm_side_pick_place': ['--box-x', '0.39', '--box-y', '0.19', '--place-x', '0.36', '--place-y', '-0.12', '--mat-z', '-0.0175'],
    'arm_pick_ros': ['A', '--x', '0.28', '--y', '0.0', '--box-h', '0.05', '--box-w', '0.04', '--mat-z', '-0.03'],
    'arm_touch_probe': ['--points', '0.25,-0.15', '--j5-margin', '6'],
    'arm_joint_test_ros': [],
    'arm_slide_pick_place': ['approach', '--s', '0.415,-0.11', '--g', '0.415,-0.185', '--m', '0.36,-0.06,0.06',
                             '--place', '0.36,0.025', '--tip-z', '-0.0075', '--j5-margin', '6'],
    'cam_calib_arm': [],
}


@pytest.fixture
def hw(monkeypatch):
    """Every hardware entry point raises if touched; returns the list of calls."""
    import rclpy as r
    import arm_joint_test_ros as T
    calls = []
    def boom(name):
        def f(*a, **k):
            calls.append(name); raise AssertionError(f'hardware call {name}')
        return f
    monkeypatch.setattr(r, 'init', boom('rclpy.init'), raising=False)
    monkeypatch.setattr(T, 'Tester', boom('Tester'))
    monkeypatch.setattr(T, 'call_enable', boom('call_enable'))
    return calls


def run(monkeypatch, name, argv):
    mod = importlib.import_module(name)
    monkeypatch.setattr(sys, 'argv', [name + '.py', *argv])
    mod.main()


@pytest.mark.parametrize('name', list(GOOD))
@pytest.mark.parametrize('bad', ['--dryrun', '--dry-run', '--bogus', '--x=0.3'])
def test_unknown_flag_exits_before_hardware(monkeypatch, hw, name, bad):
    with pytest.raises(SystemExit) as e:
        run(monkeypatch, name, GOOD[name] + [bad])
    assert e.value.code not in (0, None) and not hw


@pytest.mark.parametrize('name,flag', [(n, f) for n, f in (
    ('arm_topdown_pick_place', '--x'), ('arm_side_pick_place', '--box-x'), ('arm_pick_ros', '--mat-z'),
    ('arm_touch_probe', '--points'), ('arm_slide_pick_place', '--tip-z'))])
def test_missing_coordinates_error_unless_lab_defaults(monkeypatch, hw, name, flag):
    argv = list(GOOD[name]); i = argv.index(flag); del argv[i:i + 2]
    with pytest.raises(SystemExit) as e:
        run(monkeypatch, name, argv + ['--dry'])
    assert e.value.code not in (0, None) and not hw
    # with the explicit flag the argument check passes: the dry run then reaches planning (it may reject the lab
    # values for this offline model, but that is a planning error, never an argparse exit)
    try:
        run(monkeypatch, name, argv + ['--use-lab-defaults', '--dry'])
    except SystemExit as e:
        assert e.code in (0, None) or isinstance(e.code, str)        # SystemExit('too close to the mat') = planner, not argparse (2)
    except Exception:
        pass
    assert not hw


def test_lab_defaults_flag_reaches_dry_plan(monkeypatch, hw, capsys):
    run(monkeypatch, 'arm_topdown_pick_place', ['hover', '--use-lab-defaults', '--j5-margin', '6', '--dry'])
    assert 'plan OK' in capsys.readouterr().out and not hw


@pytest.mark.parametrize('name', ['arm_topdown_pick_place', 'arm_side_pick_place', 'arm_pick_ros', 'arm_touch_probe',
                                  'arm_slide_pick_place', 'arm_joint_test_ros', 'cam_calib_arm'])
def test_dry_makes_zero_hardware_calls(monkeypatch, hw, name):
    try:
        run(monkeypatch, name, GOOD[name] + ['--dry'])
    except (SystemExit, Exception):                   # a plan the offline model rejects must still not touch hardware
        pass
    assert not hw


def test_dry_prints_plan_joint_test(monkeypatch, hw, capsys):
    run(monkeypatch, 'arm_joint_test_ros', ['--dry'])
    assert 'nothing sent' in capsys.readouterr().out and not hw


def test_negative_comma_values_pass(monkeypatch):
    a = arm_cli.strict_args('x', ['--a-off', '--y'], argv=['--a-off', '-0.06,0.04', '--y', '-0.13'])
    assert a.a_off == '-0.06,0.04' and a.y == '-0.13'


def test_repeated_and_valueless_flags_rejected():
    for argv in (['--y', '1', '--y', '2'], ['--y']):
        with pytest.raises(SystemExit):
            arm_cli.strict_args('x', ['--y'], argv=argv)


def test_unexpected_exception_holds_pose_and_sigterm_is_interrupt(monkeypatch):
    """A non-Abort failure after the node exists runs the same hold_here() as an Abort; SIGTERM becomes KeyboardInterrupt."""
    import signal
    import arm_joint_test_ros as T
    import rclpy as r
    node = mock.MagicMock(); node.q = None; node.log = []
    node.spin_for.side_effect = RuntimeError('boom')
    monkeypatch.setattr(r, 'init', mock.MagicMock(), raising=False); monkeypatch.setattr(r, 'shutdown', mock.MagicMock(), raising=False)
    monkeypatch.setattr(T, 'Tester', lambda *a, **k: node)
    monkeypatch.setattr(T, 'OUTD', '/tmp/piper_agentic_test_logs')
    monkeypatch.setattr(sys, 'argv', ['arm_joint_test_ros.py'])
    old = signal.getsignal(signal.SIGTERM)
    try:
        with pytest.raises(SystemExit) as e:
            T.main()
        assert e.value.code == 2 and node.hold_here.called and node.destroy_node.called
        with pytest.raises(KeyboardInterrupt):
            signal.raise_signal(signal.SIGTERM)       # handler installed by sigterm_as_interrupt()
    finally:
        signal.signal(signal.SIGTERM, old)
