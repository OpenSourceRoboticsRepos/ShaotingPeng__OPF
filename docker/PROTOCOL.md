# Protocol of the stand-in simulation (fixed before the first run)

The authors did not release their PyBullet experiments. This is a stand-in made
for the replication: kinematic scenes, no rendering, no robot model. It follows
Section IV-B, Fig. 3 and Table I of the paper. It cannot prove or disprove the
paper's own numbers.

## Experiment 1, general tracking (340 frames)

| Frames | Event | Source |
|---|---|---|
| 0-74 | ball at [0.4, 0.06, 0]; mugs go from [0.4, +-0.15, 0.03] to y = 0.06 and y = -0.04 (frames 20-70) | text; final place of the right mug is ours |
| 75-149 | ball hidden by the left mug (75 frames) | Fig. 3, uncertainty curve |
| 90-130 | left mug and ball move to [0.8, 0.15], constant speed | text ("step 1 starts at frame 90"), Fig. 3 |
| 150-199 | ball visible; mug steps aside to y = 0.25 and returns | text; the 0.1 m is ours |
| 200-209 | hidden again by the same mug | Fig. 3 |
| 210-330 | ball rolls to [0.3, -0.35, 0]: 5.9 mm per frame, radius 0.04 m (0.147 rad per frame) | text; end frame and radius from the slopes of the PF curves in Fig. 3 |
| 260-292 | hidden by the tray at [0.55, -0.09, 0.2] (33 frames) | Fig. 3 |

## Experiment 2, sugar dropping (320 frames), closed loop

- Mug from [0.55, 0.45, 0] to [0.55, -0.45, 0] at constant speed, no rotation.
- Gripper waits at [0.55, 0] and follows the filter's estimate once this
  estimate passes y = 0.25: Eq. 16 with nominal gains kp = 0.1 per frame, kd = 1
  (ours: the paper gives no gains, nor eps_safe, so gains do not depend on U).
- Camera at [0.55, 0, 0.8]. The gripper is a disc of radius 0.096 m at height
  0.133 m; the mug is hidden when its centre is in the disc's projection. Both
  values come from the first and last peaks of the PF curve in Fig. 3.
- Every method drives its own gripper, so occlusions differ between methods.

## Common

- 5000 particles, released classes with their default parameters.
- Measurement noise (not in the paper): 3 mm (about one pixel) and 0.01 rad,
  Gaussian, per axis. Same noise samples for every method.
- Seeds 0-19. Repeat with seeds 100-119.
- Metric of the paper: mean over all frames of the Euclidean error, translation
  in m, rotation as the plain norm of the Euler angle difference. Also: hidden
  frames only, and the geodesic rotation angle.
- Baselines: PF_3d (released); HOLD (last measurement); CV (straight line and
  mean angular velocity of the last 10 measurements). HOLD and CV return the raw
  measurement while the object is visible.
- For information only: OPF_2d; OPF_rotfix (our change: extrapolates the
  orientation as the paper describes); noise 10 mm; dyn_thresh 0.02 (value for
  general tracking in a comment of the authors' 2023 code).

## Pass criterion

1. All released unit tests pass.
2. Exp. 1 translation: OPF mean <= 2 x 0.01138 m and below PF in >= 90 % of seeds.
3. Exp. 2 translation: OPF mean <= 2 x 0.02129 m and below PF in >= 90 % of seeds.
4. Exp. 1 rotation: OPF mean <= 2 x 0.06869 rad and below PF in >= 90 % of seeds.
5. Exp. 2 rotation: OPF mean <= 2 x 0.003411 rad and below PF in >= 90 % of seeds.
6. Exp. 1 and 2 translation: OPF mean below the better of HOLD and CV.

RESULT is PASS only if all six hold.

## Added after a two-seed trial run (seeds 900-901); nothing above was changed

For information only, not part of the criterion:

- CV50: the CV baseline with 50 measurements, the history length of the OPF.
- Exp. 1 with an unwrapped rotation: the ball's orientation is (angle, 0, 0) and
  the angle grows without limit. In the trial, both filters lost several frames at
  each jump of the Euler angles; Fig. 3 shows no such peaks while the ball is
  visible. OPF_rotline (our change) fits a line to the three angles.
- `extra_checks.py`: thrown ball, uncertainty curve, constant orientation, timing.
