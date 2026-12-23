---
venue: ICRA
year: 2024
repo: ShaotingPeng__OPF
url: https://github.com/ShaotingPeng/OPF  # now capy8ra/OPF
commit: 94ab8a1
paper: Object Permanence Filter for Robust Tracking with Interactive Robots
languages: Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/ (PROTOCOL.md, opf_sim.py, run_demo.py, extra_checks.py, patches/orientation.patch)
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: "synthetic (our stand-in scenes; the authors' PyBullet scenes and robot data are not published)"
demo: runs the 18 unit tests and a stand-in for the two simulated experiments of Table I with the released filter classes, 20 seeds, against PF_3d and two trivial baselines
run_command: "docker build -t opf:demo . && docker run --rm opf:demo"
result: partial
result_detail: "18/18 unit tests pass; stand-in scenes, 20 seeds: translation error general tracking OPF 0.0113 m / PF 0.0613 m (paper 0.0114 / 0.0629), sugar dropping 0.0080 / 0.0484 (paper 0.0213 / 0.0502); rotation criteria not met: OPF 0.661 and 0.158 rad (paper 0.069 and 0.0034), the released code predicts one constant orientation; a straight line through 50 measurements is as good as OPF for an object that moves by itself (0.0061 m in sugar dropping); 4 of 6 checks, robot experiments not testable"
fixes: "headless OpenCV instead of opencv-python (missing libxcb in a slim image); package versions pinned; simulation, trivial baselines and metrics written by us (none in the repo)"
image_size: 0.77 GB
build_minutes: 1
work_minutes: 40
date: "2026-12-23"
---

## Summary

The released classes install and run, and all 18 unit tests pass. The repository has no data, scenes or experiment
scripts, so Table I cannot be repeated as published. We rebuilt its two simulated experiments from the text and Fig. 3 as
a simple kinematic **stand-in** and ran the released classes in it.

- **Translation is close to the paper in general tracking and lower than the paper in sugar dropping.** OPF is about 5 times better than the released particle filter in general
  tracking and about 6 times in sugar dropping (paper: 5.5 and 2.4).
- **Rotation does not.** The error is 10 and 46 times the paper's, and in sugar dropping OPF is worse than the particle
  filter. During an occlusion the released code predicts the same orientation for every frame. The limit in sugar
  dropping was below our own measurement noise, so that check says nothing about the paper (see the note at the end).
- **Trivial baselines.** OPF beats "hold the last position" and a constant velocity from 10 measurements. A constant
  velocity from 50 measurements, the OPF's own history length, is on average better than OPF when the hidden object
  moves by itself. The real gain of OPF is the occluder rule: a static object that is carried away by its occluder.

## Repository

`opf.py` (`OPF_3d`, `PF_3d`, `OPF_2d`), `utils.py`, `test_opf.py`. One branch, no issues, pull
requests or releases. The current code is from March 2026; the earlier commits (September 2023) have `OPF_new.py`, no
tests and no scenes either. The project page and its repository have videos and figures only.

### Claims of the paper

| Claim | Paper | Tested here |
|---|---|---|
| General tracking, translation, OPF / PF | 0.01138 / 0.06289 m (Table I, 5 runs) | stand-in |
| General tracking, rotation, OPF / PF | 0.06869 / 0.3870 rad | stand-in |
| Sugar dropping, translation, OPF / PF | 0.02129 / 0.05018 m | stand-in |
| Sugar dropping, rotation, OPF / PF | 0.003411 / 0.01456 rad | stand-in |
| Uncertainty grows exponentially while hidden | Fig. 3: about 35 to 185 and 170; up to 200 | stand-in |
| Real time, 100 Hz | text | 5.5 ms per filter step, shared host |
| Thrown ball, 0.5 s without motion capture, parabola modelled | text, no number | small synthetic test |
| Sugar dropping with the robot | 8 of 10 | no: hardware |
| Cups game, YCB object with BundleSDF | videos | no: hardware, data not published |

## Steps

1. Read the paper (text, page image, LaTeX source), the project page, its simulation videos, the forks and the history.
2. Wrote `docker/PROTOCOL.md` with scenes, noise, seeds, metrics and the pass criterion **before the first run**. The
   criterion was not changed afterwards.
3. The README installation in `python:3.10-slim` fails at `import cv2` (`libxcb.so.1: cannot open shared object file`), a
   system library that desktops normally have. With `opencv-python-headless` the tests pass, with current packages too
   (NumPy 2).
4. Two-seed trial (seeds 900-901), then runs for information were added: a 50-measurement baseline, an unwrapped
   rotation, the thrown ball. They do not count for the criterion.
5. Main run with seeds 0-19 and a repeat with seeds 100-119.

### The stand-in scenes

Positions, order of events, 5000 particles and the metric come from the text. The occlusion intervals (75, 10 and 33
frames in general tracking) are read from Fig. 3. Ours: measurement noise (3 mm, 0.01 rad), some mug positions, the ball
radius (from the slope of the PF rotation curve), controller gains, and the size and height of the gripper (from two peaks of
the PF curve). So the **PF** curves were used to set the scenes and their agreement is partly by construction; the
**OPF** curves were used only for the occlusion intervals. There is no rendering, no blob detection and no robot model.

## Result

Mean over 20 seeds, per frame, in m and rad. Second value: repeat with seeds 100-119.

| | OPF | PF_3d | Hold | Const. velocity (10) | Const. velocity (50) | Paper OPF / PF |
|---|---|---|---|---|---|---|
| General, translation | 0.0113 / 0.0113 | 0.0613 / 0.0613 | 0.0610 / 0.0609 | 0.0534 / 0.0538 | 0.0510 | 0.0114 / 0.0629 |
| General, rotation | 0.661 / 0.663 | 0.673 / 0.667 | 0.246 / 0.246 | 0.046 / 0.050 | 0.030 | 0.069 / 0.387 |
| Sugar, translation | 0.0080 / 0.0081 | 0.0484 / 0.0497 | 0.0464 / 0.0466 | 0.0402 / 0.0418 | **0.0061** | 0.0213 / 0.0502 |
| Sugar, rotation | 0.158 / 0.168 | 0.019 / 0.018 | 0.016 / 0.016 | 0.161 / 0.178 | 0.053 | 0.0034 / 0.0146 |

```
[demo] PASS 1 unit tests: exit code 0
[demo] PASS 2 general translation: OPF 0.01133, limit 0.02276; below PF in 100% of seeds
[demo] PASS 3 sugar translation: OPF 0.00801, limit 0.04258; below PF in 100% of seeds
[demo] FAIL 4 general rotation: OPF 0.66103, limit 0.13738; below PF in 75% of seeds
[demo] FAIL 5 sugar rotation: OPF 0.15822, limit 0.00682; below PF in 20% of seeds
[demo] PASS 6 better than trivial baselines: general: OPF 0.01133 vs CV 0.05341; sugar: OPF 0.00801 vs CV 0.04021
[demo] RESULT: FAIL (4 of 6 checks; stand-in simulation)
```

The repeat gives the same six verdicts.

### Where the gain comes from (general tracking, translation error in m)

| Interval | OPF | PF_3d | Const. velocity (10) | Const. velocity (50) |
|---|---|---|---|---|
| Static ball carried by the mug, 75 frames | **0.031** | 0.217 | 0.223 | 0.216 |
| Static ball hidden again, 10 frames | 0.029 | 0.004 | 0.005 | **0.002** |
| Ball rolling under the tray, 33 frames | 0.007 | 0.104 | 0.009 | **0.002** |

The 0.03 m of OPF in the first two rows is the height difference between ball and mug: the virtual measurement is the
centre of the occluder. Fig. 3 shows the same level. In sugar dropping, OPF is below the 50-measurement
line in 20 % of the seeds only.

### Rotation

`opf.py:135-140` stores the same three angles for all 950 future frames: they are the mean angle *increment*, not an angle
that advances. For an object at a roll of 1.20 rad turning 0.02 rad per frame, the prediction is 0.02 rad for the whole
occlusion. In sugar dropping the object does not turn, yet the error is 0.16 rad. The cause is the change of sign of the
axis in lines 123-124, triggered by noise near zero rotation (see the note at the end).

A second cause is the Euler angles: each jump between -pi and pi costs both filters several frames. Fig. 3 has no such
peaks, so the authors probably used angles that do not wrap. With an unwrapped angle (for information):

| General, rotation | rad |
|---|---|
| OPF, released | 0.349 |
| PF_3d | 0.345 (paper 0.387) |
| OPF with our change, a line through the angle history | 0.044 (paper 0.069) |

So the paper's rotation result is plausible for the method it describes, but not for the released code.

### Optional patch for the orientation

`docker/patches/orientation.patch` changes `OPF_3d` in two places and is **not applied** in the image:

- the prediction fits a constant turn per frame to the last 50 orientations, and the predicted orientation advances with it;
- `update()` takes the measured angles at the turn of 2 pi nearest to the estimate. Without this line, the estimate gets
  lost for several frames when an angle jumps from pi to -pi (first version of the patch: 0.35 rad in the first row).

The limits were written before the first run (at most half the error of the released code, lower in 90 % of the seeds, 75 %
in sugar dropping). The second change was added after a trial with two other seeds and before the main runs. Error: angle
between true and estimated orientation while the moving object is hidden, seeds 0-19; in brackets seeds 100-119.

| Hidden frames, rad | Released | With the patch | PF_3d | Lower than released |
|---|---|---|---|---|
| General tracking, ball under the tray | 1.87 (1.87) | 0.111 (0.110) | 1.86 (1.86) | 100 % (100 %) |
| Sugar dropping | 0.205 (0.217) | 0.026 (0.024) | 0.021 (0.020) | 80 % (85 %) |
| Sugar dropping with a mug turning 0.03 rad per frame (extra scene) | 1.71 (1.71) | 0.038 (0.040) | 0.92 (0.94) | 100 % (100 %) |

- The translation is identical, and the 18 unit tests pass.
- For an object that does not turn, holding the last orientation (PF_3d) is still slightly better.
- The estimated angles can grow beyond pi. The plain norm of the angle differences, used in the table above and in the
  demo, is then too large (3.65 rad in general tracking), so **check 4 of the demo still fails with the patch**. With each
  difference taken modulo 2 pi, the mean over all frames is 0.053 rad with the patch and 0.387 rad without it.

### Code against the paper

| Module | Paper | Released `OPF_3d` |
|---|---|---|
| Dynamics, detection | largest displacement between any two of the last 50 frames, translation (0.01 m) **or** rotation (0.5 rad in the text, 0.01 in Algorithm 1) | displacement between now and 9 frames ago, translation only (line 99) |
| Dynamics, prediction | line for position and rotation angle | line for position; constant orientation. First prediction used is 3 frames after the last state (index 52 against 49), so about 2 frames ahead |
| Occluder | Bhattacharyya distance; the occluder's observation is the virtual measurement; two hypotheses if the two nearest differ by at most 0.01 | nearest only, no second hypothesis; the occluder's estimate instead of its observation; distance with an extra square root (`utils.py:10`), on x and y only |
| Uncertainty | Q scaled by kappa^v, kappa = 1.03, inside the update | the noise `R` never changes; `hidden_factor` (x 1.013 per frame if static, + 2 v if moving) only scales the ellipse and the curve of `plot()` and marks the first hidden frame |
| Feedback | trace of the scaled Q against a threshold; controller gains | not in `opf.py` or `utils.py`, nor in the 2023 version, although the README lists it |

- The trace of the filter's covariance stays the same during occlusions (1.00 times). The quantity stored by `plot()`,
  `exp(hidden_factor) * std_x`, grows 5.1 times in the first occlusion, close to the first peak of Fig. 3 (5.3 times), but
  1.5 times in the second (Fig. 3: 4.9 times).
- `predict()` adds the *position* velocity to the orientation particles (line 59), and `update()` resets the position weights
  but not the orientation weights (lines 66-78).
- `OPF_2d` fits a new line at every hidden frame; the paper says it does not. With its default threshold (0.03 m) the mug of
  the sugar experiment counts as static and the error is 0.059 m, worse than holding the last position.
- The 2023 version stops with a `ValueError` in the dynamics module; the current one fixes it.
- No unit test checks the dynamics module. The static-object test of `OPF_3d` enters it by chance in about half of the runs
  (147 of 300), because 500 particles are noisy; its assertions hold in both branches.

### Other checks

- Noise 10 mm: OPF 0.0158 and 0.0197 m, PF_3d 0.0666 and 0.0507 m.
- `dyn_thresh` 0.02 (a comment in the 2023 code gives it for general tracking): no change in general tracking; sugar
  dropping 0.036 m with a large spread, as some runs take the mug for static.
- Thrown ball, 0.5 s hidden at 100 Hz (6 m/s forward, 4 m/s up; our values): OPF is 2.7 m off at the end, constant
  velocity (10) 1.4 m. This comes from the geometry: a straight line through the 0.5 s before, without noise or filter,
  is 2.65 m off. A first-degree polynomial cannot follow a parabola; how the authors obtained their result is not described.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ShaotingPeng__OPF.git
cd ShaotingPeng__OPF
docker build -t opf:demo .
docker run --rm opf:demo                       # about 3 minutes
mkdir -p <out> && chmod 777 <out>
docker run --rm -e OPF_EXTRA=1 -e OPF_OUT=/out -v <out>:/out opf:demo   # about 20 minutes
docker run --rm -v <out>:/out:ro opf:demo python docker/extra_checks.py /out/traces.npz
```

The optional patch: `git apply docker/patches/orientation.patch` before the build (the patch is only in this branch, not in
`osrr-replication`).

## Limitations / notes

- The simulation is ours. It cannot confirm or refute Table I, and it is the reason why the result cannot be `success`.
- The 50-measurement baseline was added after the two-seed trial; check 6 uses the 10-measurement one fixed before.
- Run with 2 CPUs on a shared host; the time per step is only indicative.

## Reviewer note (main session, 2026-12-23)

- Result `partial` confirmed: the scenes, the noise and the evaluation are ours, and the experiments with the robot cannot be tested.
- The table (translation and rotation, five methods, 20 seeds) and the share of seeds in which OPF beats PF_3d were recomputed from the saved traces and agree. The criterion file is older than the first run, and only the marked section was added later.
- **Check 5 (sugar dropping, rotation) could not be met by the filters in our scene.** Its limit is 0.0068 rad, but our measurement noise of 0.01 rad per axis alone gives 0.016 rad, and OPF has 0.011 rad while the object is visible. The noise is our choice, so this FAIL says nothing about the paper. The comparison with PF_3d in the same scene is still valid: OPF 0.158, PF_3d 0.019 rad.
- **The cause of that 0.158 rad is the change of sign in `opf.py:123-127`.** Near zero rotation the axis is noise, so about 40 of the 50 stored angles become 4 pi minus the angle. The mean step in line 133 is just (last - first) / 49. If the last angle was changed and the first was not, it is 4 pi / 49 = 0.256 rad, else about 0. This was recomputed from the stored history of all 20 seeds: 16 give 0.256 and 4 give 0, and the filter holds that same value (0.25 to 0.26, or 0.00) during the whole occlusion.
- The constant orientation in lines 135-139 (the three angles do not depend on `i`) was confirmed in the source.
- The results of the optional orientation patch were recomputed from the raw files and agree; its limits were written before the main runs. The branch was built from a fresh clone and its demo run.
