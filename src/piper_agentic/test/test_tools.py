"""Regression tests for the 2026-10-22 lab fixes: one fingertip offset everywhere, the joint test's default feedback topic,
the touch probe's input range, and the offline contact analyzer on real tape probes (no hardware, no ROS graph)."""
import csv
import inspect
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)


def test_one_fingertip_offset():
    """Every planner uses the measured fingertip offset (finger mesh: TCP + 0.038 m); arm_pick_ros had a stale 0.052."""
    import arm_pick_ros, arm_side_pick_place, arm_slide_pick_place, arm_topdown_pick_place, arm_touch_probe
    for m in (arm_pick_ros, arm_side_pick_place, arm_slide_pick_place, arm_topdown_pick_place, arm_touch_probe):
        assert m.TIP == pytest.approx(0.038), m.__name__


def test_joint_test_default_feedback_topic():
    """Default = the driver's own contract (start_single_piper.launch.py / dashboard REAL stack)."""
    import arm_joint_test_ros
    assert inspect.signature(arm_joint_test_ros.Tester.__init__).parameters['fb_topic'].default == '/joint_states_single'


def test_touch_probe_accepts_front_edge_points():
    """x up to 0.46 m is accepted (reach is checked by IK + path planning); 0.40 used to be a hard cap."""
    r = subprocess.run([sys.executable, os.path.join(SCRIPTS, 'arm_touch_probe.py'), '--points', '0.41,0.0', '--z-start',
                        '0.032', '--z-min', '-0.007', '--j5-margin', '6', '--dry'], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and 'plan OK' in r.stdout, r.stdout + r.stderr
    r = subprocess.run([sys.executable, os.path.join(SCRIPTS, 'arm_touch_probe.py'), '--points', '0.50,0.0', '--dry'],
                       capture_output=True, text=True, timeout=60)
    assert r.returncode != 0                                            # typo-level inputs are still refused


def test_offline_contact_analyzer_on_tape_probes():
    """Real 2026-10-22 probes on a 6 cm tape (top -3 mm) on the foam mat: the live detector missed -0.034 (contact) and
    false-fired at -0.054 (+0.6 mm, above the tape); +0.017 stopped right after contact."""
    import probe_effort_offline as P
    res = P.analyze(csv.DictReader(open(os.path.join(HERE, 'data', 'probe_tape_2026-10-22.csv'))))
    v = {k: r['verdict'] for k, r in res.items()}
    assert v == {'0.394,-0.007': 'CONTACT', '0.375,-0.054': 'UNCERTAIN', '0.375,-0.034': 'CONTACT',
                 '0.375,0.021': 'none', '0.375,0.017': 'CONTACT'}
    assert -0.006 < res['0.375,-0.034']['surface'] < -0.002                # tape top -3 mm (reads 2-3 mm low on foam)


def test_topdown_drop_and_pinch_options_plan():
    """The 2026-10-22 lab runs as options: drop the yellow tape into the duct tape (air release above the hole) and
    pinch-carry the duct tape by its wall. Their dry-run plans must stay as run on the arm."""
    S = os.path.join(SCRIPTS, 'arm_topdown_pick_place.py')
    drop = ['--x', '0.391', '--y', '0.132', '--top', '-0.003', '--mat-z', '-0.0175', '--place-x', '0.349', '--place-y', '-0.146',
            '--via', '0.33,0.0', '--a-off', '0.0,0.02', '--width', '0.059', '--lift-tip', '0.020', '--carry-tip', '0.0515',
            '--rel-tip', '0.048', '--j5-margin', '6', '--dry']
    r = subprocess.run([sys.executable, S, 'hover', *drop], capture_output=True, text=True, timeout=120)
    assert 'plan OK' in r.stdout and 'place TCP [ 0.349 -0.146  0.086]' in r.stdout, r.stdout + r.stderr
    pinch = ['--x', '0.303', '--y', '-0.146', '--yaw', '-90', '--top', '0.033', '--mat-z', '-0.0175', '--clear', '0.008',
             '--grasp-tip', '0.021', '--open-w', '0.035', '--width', '0.014', '--lift-tip', '0.066', '--carry-tip', '0.045',
             '--via', '0.345,-0.113', '--place-x', '0.384', '--place-y', '-0.08', '--rel-tip', '0.022', '--a-off', '0.0,0.01',
             '--j5-margin', '6', '--dry']
    r = subprocess.run([sys.executable, S, 'hover', *pinch], capture_output=True, text=True, timeout=120)
    assert 'plan OK' in r.stdout and 'fingertips +21.0 mm, box top +33.0' in r.stdout, r.stdout + r.stderr
