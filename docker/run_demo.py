"""Unit tests of the authors, then the stand-in simulation. See PROTOCOL.md.

Environment: OPF_SEEDS (20), OPF_SEED0 (0), OPF_WORKERS (2), OPF_OUT (a new
temporary folder), OPF_EXTRA=1 (also the runs that are for information only).
"""
import json
import os
import subprocess  # nosec B404
import sys
import tempfile
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import pybullet as pb
from scipy.spatial.transform import Rotation

import opf_sim

PAPER = {("general", "OPF"): (0.01138, 0.06869), ("general", "PF"): (0.06289, 0.3870),
         ("sugar", "OPF"): (0.02129, 0.003411), ("sugar", "PF"): (0.05018, 0.01456)}
RUN = {"general": opf_sim.run_general, "sugar": opf_sim.run_sugar}


def job(args):
    exp, name, seed, tag, kwargs = args
    start = time.perf_counter()
    gt, est, hidden, info = RUN[exp](name, seed, **kwargs)
    row = {"exp": exp, "method": name, "seed": seed, "tag": tag,
           "seconds": time.perf_counter() - start}
    row.update({k: float(v) for k, v in opf_sim.metrics(gt, est, hidden).items()})
    return row, (gt, est, hidden, info)


def check_euler():
    """The scene uses SciPy angles, the filter PyBullet's: same convention?"""
    ang = np.array([0.3, -0.7, 1.9])
    a = np.array(pb.getQuaternionFromEuler(ang))
    b = Rotation.from_euler("xyz", ang).as_quat()
    return min(np.abs(a - b).max(), np.abs(a + b).max()) < 1e-6


def main():
    out = Path(os.environ.get("OPF_OUT") or tempfile.mkdtemp(prefix="opf_"))
    seeds = int(os.environ.get("OPF_SEEDS", "20"))
    seed0 = int(os.environ.get("OPF_SEED0", "0"))
    print("[demo] 1/2 unit tests of the authors", flush=True)
    tests = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider",
                            "test_opf.py"], check=False)  # nosec B603
    if not check_euler():
        sys.exit("[demo] Euler conventions differ")
    print(f"[demo] 2/2 STAND-IN simulation (not the authors' scenes), "
          f"{seeds} seeds from {seed0}", flush=True)
    jobs = [(e, m, s, "main", {}) for e in RUN for m in ("OPF", "PF", "HOLD", "CV")
            for s in range(seed0, seed0 + seeds)]
    if os.environ.get("OPF_EXTRA") == "1":
        rng = range(seed0, seed0 + seeds)
        jobs += [(e, m, s, "main", {}) for e in RUN for m in ("OPF_rotfix", "OPF_2d", "CV50")
                 for s in rng]
        jobs += [(e, m, s, "noise10mm", {"sigma": 0.01}) for e in RUN
                 for m in ("OPF", "PF", "HOLD", "CV") for s in rng]
        jobs += [(e, "OPF", s, "dyn0.02", {"dyn_thresh": 0.02}) for e in RUN for s in rng]
        jobs += [("general", m, s, "unwrapped", {"unwrapped": True})
                 for m in ("OPF", "PF", "HOLD", "OPF_rotline") for s in rng]
    rows, traces = [], {}
    with Pool(int(os.environ.get("OPF_WORKERS", "2"))) as pool:
        for row, trace in pool.imap(job, jobs):
            rows.append(row)
            key = "{exp}_{method}_{tag}_{seed}".format(**row)
            for part, value in zip(("gt", "est", "hidden", "info"), trace):
                traces[f"{key}_{part}"] = value
    (out / "rows.json").write_text(json.dumps(rows, indent=0))
    np.savez_compressed(out / "traces.npz", **traces)

    def col(exp, name, key, tag="main"):
        return np.array([r.get(key, np.nan) for r in rows
                         if (r["exp"], r["method"], r["tag"]) == (exp, name, tag)])

    print("\nmean +- std over seeds; translation in m, rotation in rad")
    print(f"{'experiment':10}{'run':11}{'method':12}{'transl.':>18}{'paper':>9}{'hidden':>9}"
          f"{'max':>8}{'rotation':>21}{'paper':>10}{'geodesic':>10}{'frames hid.':>12}")
    for exp, name, tag in dict.fromkeys((r["exp"], r["method"], r["tag"]) for r in rows):
        def c(key):
            return col(exp, name, key, tag)
        pt, pr = PAPER.get((exp, name), ("-", "-")) if tag == "main" else ("-", "-")
        rot = f"{c('r').mean():.5f} +- {c('r').std():.5f}" if name != "OPF_2d" else "-"
        geo = f"{c('geo').mean():.4f}" if name != "OPF_2d" else "-"
        print(f"{exp:10}{tag:11}{name:12}{c('t').mean():9.5f} +- {c('t').std():.5f}{pt:>9}"
              f"{c('t_hid').mean():9.4f}{c('t_max').mean():8.3f}{rot:>21}{pr:>10}{geo:>10}"
              f"{c('hidden').mean():12.1f}")
    checks = [("1 unit tests", tests.returncode == 0, f"exit code {tests.returncode}")]
    num = 2
    for key, idx, word in (("t", 0, "translation"), ("r", 1, "rotation")):
        for exp in RUN:
            o, p = col(exp, "OPF", key), col(exp, "PF", key)
            limit, wins = 2 * PAPER[exp, "OPF"][idx], np.mean(o < p)
            checks.append((f"{num} {exp} {word}", o.mean() <= limit and wins >= 0.9,
                           f"OPF {o.mean():.5f}, limit {limit:.5f}; below PF in {wins:.0%} of seeds"))
            num += 1
    detail, good = [], True
    for exp in RUN:
        o = col(exp, "OPF", "t").mean()
        best = min(("HOLD", "CV"), key=lambda m: col(exp, m, "t").mean())
        b = col(exp, best, "t").mean()
        good = good and o < b
        detail.append(f"{exp}: OPF {o:.5f} vs {best} {b:.5f}")
    checks.append(("6 better than trivial baselines", good, "; ".join(detail)))
    print()
    for name, ok, text in checks:
        print(f"[demo] {'PASS' if ok else 'FAIL'} {name}: {text}")
    print(f"[demo] results in {out}")
    passed = sum(bool(c[1]) for c in checks)
    print(f"[demo] RESULT: {'PASS' if passed == len(checks) else 'FAIL'} "
          f"({passed} of {len(checks)} checks; stand-in simulation)")


if __name__ == "__main__":
    main()
