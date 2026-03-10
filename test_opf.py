"""Unit tests for the Object Permanence Filter (OPF).

Run with:
    python -m pytest test_opf.py -v
"""

import numpy as np
import pytest
from opf import OPF_3d, OPF_2d, PF_3d


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def run_filter_steps(f, measurement, n=5):
    """Run n standard predict/update/resample cycles."""
    for _ in range(n):
        f.predict()
        f.update(measurement)
        f.systematic_resample()
        f.resample_from_index()


def make_mock_occluder_3d(pos=None, cov=None, name="mock"):
    """Create a minimal object that satisfies the OPF_3d occluder interface."""
    occ = OPF_3d(num_particles=500, name=name)
    if pos is not None:
        occ.curr_pos = np.array(pos, dtype=float)
    if cov is not None:
        occ.cov = np.array(cov, dtype=float)
    return occ


def make_mock_occluder_2d(pos=None, cov=None, name="mock"):
    """Create a minimal object that satisfies the OPF_2d occluder interface."""
    occ = OPF_2d(num_particles=500, name=name)
    if pos is not None:
        occ.curr_pos = np.array(pos, dtype=float)
    if cov is not None:
        occ.cov = np.array(cov, dtype=float)
    return occ


# ---------------------------------------------------------------------------
# OPF_3d
# ---------------------------------------------------------------------------

class TestOPF3d:

    def test_init(self):
        f = OPF_3d(num_particles=200, name="test")
        assert f.particles.shape == (200, 3)
        assert f.particles1.shape == (200, 3)
        assert f.weights.shape == (200,)
        assert np.isclose(f.weights.sum(), 1.0)
        assert f.hidden_factor == 1
        assert len(f.trajectory) == 2

    def test_weights_normalized_after_update(self):
        f = OPF_3d(num_particles=500)
        meas = np.array([0.1, 0.2, 0.3, 0.0, 0.0, 0.0])
        f.predict()
        f.update(meas)
        assert np.isclose(f.weights.sum(), 1.0)
        assert np.isclose(f.weights1.sum(), 1.0)

    def test_trajectory_grows_after_update(self):
        f = OPF_3d(num_particles=500)
        meas = np.array([0.0, 0.0, 0.5, 0.0, 0.0, 0.0])
        run_filter_steps(f, meas, n=3)
        assert len(f.trajectory) == 5  # 2 initial + 3 updates

    def test_estimate_converges_toward_measurement(self):
        f = OPF_3d(num_particles=2000)
        target = np.array([0.5, 0.5, 0.5, 0.0, 0.0, 0.0])
        run_filter_steps(f, target, n=30)
        assert np.linalg.norm(f.curr_pos - target[:3]) < 0.3

    def test_resample_preserves_weight_sum(self):
        f = OPF_3d(num_particles=500)
        meas = np.array([0.1, 0.1, 0.1, 0.0, 0.0, 0.0])
        f.predict()
        f.update(meas)
        f.systematic_resample()
        f.resample_from_index()
        assert np.isclose(f.weights.sum(), 1.0)
        assert np.isclose(f.weights1.sum(), 1.0)

    def test_hidden_factor_resets_on_visible_update(self):
        f = OPF_3d(num_particles=500)
        f.hidden_factor = 3.5
        meas = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        f.update(meas, hidden=0)
        assert f.hidden_factor == 1

    def test_op_update_static_occluder_module(self):
        """OP_update with a static object should use the occluder module."""
        f = OPF_3d(num_particles=500, name="target")
        meas = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        # Run enough steps so the filter has converged (low displacement) and
        # trajectory has >= 50 entries (needed if dynamic branch were triggered)
        run_filter_steps(f, meas, n=60)

        occluder = make_mock_occluder_3d(pos=[0.1, 0.1, 0.1], name="box")
        traj_len_before = len(f.trajectory)

        f.predict()
        f.OP_update([occluder])
        f.systematic_resample()
        f.resample_from_index()

        # Trajectory should have grown and hidden_factor should have increased
        assert len(f.trajectory) > traj_len_before
        assert f.hidden_factor > 1


# ---------------------------------------------------------------------------
# PF_3d (baseline)
# ---------------------------------------------------------------------------

class TestPF3d:

    def test_init(self):
        f = PF_3d(num_particles=200, name="baseline")
        assert f.particles.shape == (200, 3)
        assert np.isclose(f.weights.sum(), 1.0)

    def test_weights_normalized_after_update(self):
        f = PF_3d(num_particles=500)
        meas = np.array([0.1, 0.2, 0.3, 0.0, 0.0, 0.0])
        f.predict()
        f.update(meas)
        assert np.isclose(f.weights.sum(), 1.0)

    def test_estimate_converges_toward_measurement(self):
        f = PF_3d(num_particles=2000)
        target = np.array([0.5, 0.5, 0.5, 0.0, 0.0, 0.0])
        run_filter_steps(f, target, n=30)
        assert np.linalg.norm(f.curr_pos - target[:3]) < 0.3

    def test_op_update_holds_state(self):
        """PF_3d.OP_update should append current position without changing it."""
        f = PF_3d(num_particles=500)
        meas = np.array([0.1, 0.1, 0.1, 0.0, 0.0, 0.0])
        run_filter_steps(f, meas, n=5)
        pos_before = f.curr_pos.copy()
        f.OP_update()
        assert np.allclose(f.curr_pos, pos_before)


# ---------------------------------------------------------------------------
# OPF_2d
# ---------------------------------------------------------------------------

class TestOPF2d:

    def test_init(self):
        f = OPF_2d(num_particles=200, name="marker")
        assert f.particles.shape == (200, 2)
        assert f.weights.shape == (200,)
        assert np.isclose(f.weights.sum(), 1.0)
        assert f.hidden_factor == 1

    def test_weights_normalized_after_update(self):
        f = OPF_2d(num_particles=500)
        meas = np.array([0.3, 0.4])
        f.predict()
        f.update(meas)
        assert np.isclose(f.weights.sum(), 1.0)

    def test_trajectory_grows_after_update(self):
        f = OPF_2d(num_particles=500)
        meas = np.array([0.0, 0.5])
        run_filter_steps(f, meas, n=4)
        assert len(f.trajectory) == 6  # 2 initial + 4 updates

    def test_estimate_converges_toward_measurement(self):
        f = OPF_2d(num_particles=2000)
        target = np.array([0.5, -0.3])
        run_filter_steps(f, target, n=30)
        assert np.linalg.norm(f.curr_pos - target) < 0.3

    def test_resample_preserves_weight_sum(self):
        f = OPF_2d(num_particles=500)
        meas = np.array([0.1, 0.1])
        f.predict()
        f.update(meas)
        f.systematic_resample()
        f.resample_from_index()
        assert np.isclose(f.weights.sum(), 1.0)

    def test_hidden_factor_resets_on_visible_update(self):
        f = OPF_2d(num_particles=500)
        f.hidden_factor = 2.0
        f.update(np.array([0.0, 0.0]), hidden=0)
        assert f.hidden_factor == 1

    def test_op_update_static_occluder_module(self):
        """OP_update with a static object should use the occluder module."""
        f = OPF_2d(num_particles=500, name="target")
        meas = np.array([0.0, 0.0])
        run_filter_steps(f, meas, n=15)

        occluder = make_mock_occluder_2d(pos=[0.2, 0.2], name="box")
        traj_len_before = len(f.trajectory)

        f.predict()
        f.OP_update([occluder])
        f.systematic_resample()
        f.resample_from_index()

        assert len(f.trajectory) > traj_len_before
        assert f.hidden_factor > 1
