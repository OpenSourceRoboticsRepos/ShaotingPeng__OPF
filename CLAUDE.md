# CLAUDE.md

Object Permanence Filter (OPF), ICRA 2024 (arXiv 2403.08231): a particle filter
that keeps tracking an object while it is hidden.

## Code

- `opf.py`: `OPF_3d` (position and Euler angles, two particle sets), `PF_3d`
  (baseline: holds its state while hidden), `OPF_2d`.
- `utils.py`: Bhattacharyya distance, PyBullet camera helpers.
- `test_opf.py`: 18 unit tests. None checks the dynamics module.
- No data, no simulation scenes, no experiment scripts.

One step: `predict()`, then `update(meas)` or `OP_update(occluders)`, then
`systematic_resample()` and `resample_from_index()`. `OP_update` needs 50 earlier
steps (dynamics module) and at least one visible occluder (static object).

## Build and run

    docker build -t osrr/shaotingpeng__opf:demo .
    docker run --rm --cpus=2 osrr/shaotingpeng__opf:demo

CPU only. The default command runs the unit tests and a stand-in simulation with
20 seeds. `OPF_SEEDS`, `OPF_SEED0`, `OPF_WORKERS`, `OPF_OUT` and `OPF_EXTRA=1`
change it (see `docker/run_demo.py`).

## Docker files

- `Dockerfile`: Python 3.10, pinned packages, headless OpenCV.
- `docker/PROTOCOL.md`: scenes, sources of every number, pass criterion.
- `docker/opf_sim.py`: scenes, baselines, metrics (ours, not the authors').
- `docker/run_demo.py`: demo and result line.
- `docker/extra_checks.py`: thrown ball, uncertainty curve, orientation, timing.

Expected result: `RESULT: FAIL (4 of 6 checks)`. The translation checks pass, the
two rotation checks do not (see the replication log).
