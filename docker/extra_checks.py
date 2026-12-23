"""Checks for information only: how the released code behaves in single points.

Usage: python docker/extra_checks.py [traces.npz of run_demo.py]
"""
import sys
import time

import numpy as np

import opf_sim
from opf import OPF_3d


def thrown_ball(name, seed, rate=100):
    """Mocap experiment of the paper: 0.5 s seen, then 0.5 s without data."""
    rng = np.random.default_rng(seed)
    np.random.seed(seed)
    t = np.arange(rate) / rate
    gt = np.zeros((rate, 6))
    gt[:, 0] = 6 * t
    gt[:, 2] = 1.2 + 4 * t - 0.5 * 9.81 * t ** 2
    meas = gt + rng.normal(size=gt.shape) * 0.001
    tracker = opf_sim.make(name)
    est = [tracker.step(m if k < rate // 2 else None, []) for k, m in enumerate(meas)]
    err = np.linalg.norm(np.array(est)[:, :3] - gt[:, :3], axis=1)
    return err[rate // 2:].mean(), err[-1]


def constant_orientation(seed=0):
    """All predicted orientations of one occlusion, for a turning object."""
    np.random.seed(seed)
    f = OPF_3d(num_particles=5000)
    for k in range(70):
        f.predict()
        if k < 60:
            f.update(np.array([0.005 * k, 0, 0, 0.02 * k, 0, 0]))
        else:
            f.OP_update([])
        f.systematic_resample()
        f.resample_from_index()
    pred = np.array(f.future_pred)
    return pred[0, 3:], np.ptp(pred[:, 3:], axis=0).max(), 0.02 * 60


def timing(steps=100):
    f = OPF_3d(num_particles=5000)
    start = time.perf_counter()
    for _ in range(steps):
        f.predict()
        f.update(np.zeros(6))
        f.systematic_resample()
        f.resample_from_index()
    return 1000 * (time.perf_counter() - start) / steps


def uncertainty(path):
    """Growth of the plotted uncertainty and of the real covariance."""
    data = np.load(path)
    for exp, a, b, paper in (("general", 75, 150, "about 185/35 = 5.3"),
                             ("general", 260, 293, "about 170/35 = 4.9"),
                             ("sugar", 80, 320, "about 200")):
        plotted, real, factor = [], [], []
        for key in data.files:
            if key.startswith(f"{exp}_OPF_main_") and key.endswith("_info"):
                info = data[key]
                curve = np.exp(info[:, 0]) * info[:, 1]
                plotted.append(curve[a:b].max() / np.median(curve[20:70]))
                real.append(np.median(info[b - 10:b, 2]) / np.median(info[20:70, 2]))
                factor.append(info[a:b, 0].max())
        print(f"[extra] {exp} frames {a}-{b}: exp(hidden_factor)*std_x grows "
              f"{np.mean(plotted):.2f}x (Fig. 3: {paper}); hidden_factor up to "
              f"{np.mean(factor):.2f}; trace of the filter covariance {np.mean(real):.2f}x")


def main():
    for name in ("OPF", "PF", "HOLD", "CV"):
        res = np.array([thrown_ball(name, s) for s in range(20)])
        print(f"[extra] thrown ball, 0.5 s hidden, {name}: mean error "
              f"{res[:, 0].mean():.3f} m, at the end {res[:, 1].mean():.3f} m (20 seeds)")
    first, spread, truth = constant_orientation()
    print(f"[extra] object turning 0.02 rad per frame, roll {truth:.2f} rad when hidden: "
          f"predicted orientation {np.round(first, 4)}, change over 950 steps {spread:.1e}")
    print(f"[extra] one filter step, 5000 particles: {timing():.1f} ms (shared host)")
    if len(sys.argv) > 1:
        uncertainty(sys.argv[1])


if __name__ == "__main__":
    main()
