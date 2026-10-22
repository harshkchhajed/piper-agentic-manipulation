"""piper_agentic kinematics + DLS IK reproduce the original development code used in the 2026-10-21 runs (golden
data generated from its forward kinematics and offline DLS IK solver)."""
import json
import os
import numpy as np
import pytest

from piper_agentic import kinematics, dls_ik

G = json.load(open(os.path.join(os.path.dirname(__file__), 'data', 'golden_kinematics.json')))


@pytest.fixture(scope='module')
def K():
    return kinematics.kin()


def test_chain(K):
    assert K.names == G['names']
    assert np.allclose(K.lo, G['lo']) and np.allclose(K.hi, G['hi']) and np.allclose(K.tool, G['tool'])


def test_fk_and_jacobian(K):
    for r in G['fk']:
        q = np.array(r['q']); p, R = K.fk(q)
        assert np.allclose(p, r['p'], atol=1e-12) and np.allclose(R, r['R'], atol=1e-12)
        assert np.allclose(K.jacobian(q)[0], r['J'], atol=1e-12)


def test_dls_ik(K):
    from scipy.spatial.transform import Rotation as Rot
    Rdown = Rot.from_euler('y', 180, degrees=True).as_matrix()
    seed = np.array([0.0, 0.5, -0.5, 0.0, 0.0, 0.0])
    for r in G['ik']:
        q, ep, eo = dls_ik.solve(K, np.array(r['p']), Rdown, seed, K.lo, K.hi, iters=120, w=0.3)
        assert np.allclose(q, r['q'], atol=1e-10) and abs(ep - r['ep']) < 1e-10 and abs(eo - r['eo']) < 1e-10


def test_fk_ik_round_trip(K):
    """Reachable straight-down targets inside the pick workspace come back to within 1 mm."""
    from scipy.spatial.transform import Rotation as Rot
    Rdown = Rot.from_euler('y', 180, degrees=True).as_matrix()
    seed = np.array([0.0, 0.5, -0.5, 0.0, 0.0, 0.0])
    for p in ([0.30, 0.0, 0.10], [0.35, 0.15, 0.05], [0.35, -0.13, 0.06]):
        q, ep, eo = dls_ik.solve(kinematics.kin(), np.array(p), Rdown, seed, K.lo, K.hi, iters=120, w=0.3)
        assert ep < 1e-3 and eo < 1e-2
        assert np.all(q >= K.lo) and np.all(q <= K.hi)
