"""Stand-in for the simulated experiments of the OPF paper (see PROTOCOL.md).

Uses the released classes unchanged. Not the authors' PyBullet scenes.
"""
import numpy as np
from scipy.spatial.transform import Rotation

from opf import OPF_2d, OPF_3d, PF_3d

PARTICLES = 5000
CV_WINDOW = 10
SUGAR_FRAMES = 320
GENERAL_FRAMES = 340


def lerp(a, b, k, k0, k1):
    s = np.clip((k - k0) / (k1 - k0), 0.0, 1.0)
    return (1 - s) * np.asarray(a, float) + s * np.asarray(b, float)


def general_scene(unwrapped=False):
    """Ground truth of experiment 1: ball, occluders and hidden flags."""
    n = GENERAL_FRAMES
    ball = np.zeros((n, 6))
    left, right, tray = np.zeros((n, 6)), np.zeros((n, 6)), np.zeros((n, 6))
    tray[:, :3] = [0.55, -0.09, 0.2]
    start, target, end = [0.4, 0.06, 0], [0.8, 0.15, 0], [0.3, -0.35, 0]
    travel = np.subtract(end, target)
    dist = np.linalg.norm(travel)
    axis = np.cross([0, 0, 1], travel / dist)
    for k in range(n):
        ball[k, :3] = lerp(start, target, k, 90, 130)
        if k > 210:
            ball[k, :3] = lerp(target, end, k, 210, 330)
            angle = dist * min((k - 210) / 120, 1.0) / 0.04
            if unwrapped:
                ball[k, 3] = angle
            else:
                ball[k, 3:] = Rotation.from_rotvec(angle * axis).as_euler("xyz")
        left[k, :3] = lerp([0.4, 0.15, 0.03], [0.4, 0.06, 0.03], k, 20, 70)
        if k > 90:
            left[k, :3] = lerp([0.4, 0.06, 0.03], [0.8, 0.15, 0.03], k, 90, 130)
        if k >= 150:
            aside = lerp([0], [0.1], k, 150, 165) - lerp([0], [0.1], k, 185, 200)
            left[k, 1] += aside[0]
        right[k, :3] = lerp([0.4, -0.15, 0.03], [0.4, -0.04, 0.03], k, 20, 70)
    hidden = np.zeros(n, bool)
    for a, b in ((75, 150), (200, 210), (260, 293)):
        hidden[a:b] = True
    return ball, [left, right, tray], hidden


class OPFRotFix(OPF_3d):
    """Our variant: orientation follows the mean angular velocity of the history.

    The released code repeats one constant orientation, built from the mean
    angle increment, for the whole occlusion.
    """

    def update(self, measurement, hidden=0):
        if hidden and not self.static and self.hidden_count > 0:
            if self.hidden_count == 1:
                rots = Rotation.from_euler("xyz", np.array(self.trajectory[-50:])[:, 3:])
                self.omega = np.median((rots[1:] * rots[:-1].inv()).as_rotvec(), axis=0)
                self.base = rots[-1]
            turn = Rotation.from_rotvec((self.hidden_count + 2) * self.omega)
            measurement = np.array(measurement, float)
            measurement[3:] = (turn * self.base).as_euler("xyz")
        super().update(measurement, hidden=hidden)


class OPFRotLine(OPF_3d):
    """Our variant for unwrapped angles: a line through each angle's history."""

    def update(self, measurement, hidden=0):
        if hidden and not self.static and self.hidden_count > 0:
            if self.hidden_count == 1:
                self.line = np.polyfit(np.arange(50), np.array(self.trajectory[-50:])[:, 3:], 1)
            measurement = np.array(measurement, float)
            measurement[3:] = self.line[0] * (51 + self.hidden_count) + self.line[1]
        super().update(measurement, hidden=hidden)


class FilterTracker:
    """Runs a released filter with the call order of the README."""

    def __init__(self, cls, dyn_thresh=None, dims=6):
        self.f = cls(num_particles=PARTICLES)
        self.dims = dims
        if dyn_thresh is not None:
            self.f.dyn_thresh = dyn_thresh

    def step(self, meas, occluders):
        f = self.f
        f.predict()
        if meas is not None:
            f.update(meas[:self.dims])
        else:
            f.OP_update(occluders)
        f.systematic_resample()
        f.resample_from_index()
        return np.array(f.trajectory[-1])

    def info(self):
        """hidden_factor, std_x as used by plot(), trace of the covariance."""
        return [self.f.hidden_factor, float(np.std(self.f.particles[:, 0])),
                float(np.trace(self.f.cov)), self.f.static]


class Hold:
    def __init__(self):
        self.hist = [np.zeros(6)]

    def step(self, meas, _occluders):
        if meas is not None:
            self.hist.append(np.array(meas))
        return self.hist[-1].copy()

    def info(self):
        return [np.nan] * 4


class ConstantVelocity(Hold):
    def __init__(self, window=CV_WINDOW):
        super().__init__()
        self.hist, self.count, self.window = [], 0, window

    def step(self, meas, _occluders):
        if meas is not None:
            # a history that spans an occlusion would give a wrong speed
            if self.count:
                self.hist = []
            self.count = 0
            self.hist.append(np.array(meas))
            return self.hist[-1].copy()
        if self.count == 0 and len(self.hist) >= 2:
            h = np.array(self.hist[-self.window:])
            t = np.arange(len(h)) - (len(h) - 1)
            self.fit = np.polyfit(t, h[:, :3], 1)
            rots = Rotation.from_euler("xyz", h[:, 3:])
            self.omega = (rots[1:] * rots[:-1].inv()).as_rotvec().mean(axis=0)
            self.base = rots[-1]
        elif self.count == 0:
            self.fit = np.vstack([np.zeros(3), self.hist[-1][:3]])
            self.omega = np.zeros(3)
            self.base = Rotation.from_euler("xyz", self.hist[-1][3:])
        self.count += 1
        rot = Rotation.from_rotvec(self.count * self.omega) * self.base
        return np.hstack([self.fit[0] * self.count + self.fit[1], rot.as_euler("xyz")])


def make(name, dyn_thresh=None):
    if name == "OPF":
        return FilterTracker(OPF_3d, dyn_thresh)
    if name == "OPF_rotfix":
        return FilterTracker(OPFRotFix, dyn_thresh)
    if name == "PF":
        return FilterTracker(PF_3d)
    if name == "OPF_2d":
        return FilterTracker(OPF_2d, dims=2)
    if name == "OPF_rotline":
        return FilterTracker(OPFRotLine, dyn_thresh)
    if name == "CV50":
        return ConstantVelocity(50)
    return Hold() if name == "HOLD" else ConstantVelocity()


def noise(rng, n, sigma):
    out = rng.normal(size=(n, 6))
    out[:, :3] *= sigma
    out[:, 3:] *= 0.01
    return out


def run_general(name, seed, sigma=0.003, dyn_thresh=None, unwrapped=False):
    rng = np.random.default_rng(seed)
    np.random.seed(seed)
    gt, occ_gt, hidden = general_scene(unwrapped)
    n = len(gt)
    meas = gt + noise(rng, n, sigma)
    occ_meas = [o + noise(rng, n, sigma) for o in occ_gt]
    tracker = make(name, dyn_thresh)
    occ = []
    if name.startswith("OPF"):
        cls, dims = (OPF_2d, 2) if name == "OPF_2d" else (OPF_3d, 6)
        occ = [FilterTracker(cls, dims=dims) for _ in occ_gt]
    est, info = [], []
    for k in range(n):
        for o, m in zip(occ, occ_meas):
            o.step(m[k], [])
        est.append(tracker.step(None if hidden[k] else meas[k], [o.f for o in occ]))
        info.append(tracker.info())
    return gt, np.array(est), hidden, np.array(info, float)


def run_sugar(name, seed, sigma=0.003, dyn_thresh=None):
    rng = np.random.default_rng(seed)
    np.random.seed(seed)
    n = SUGAR_FRAMES
    gt = np.zeros((n, 6))
    gt[:, 0] = 0.55
    gt[:, 1] = np.linspace(0.45, -0.45, n)
    meas = gt + noise(rng, n, sigma)
    hand_noise = noise(rng, n, sigma)
    tracker = make(name, dyn_thresh)
    dims = 2 if name == "OPF_2d" else 6
    hand_f = None
    if name.startswith("OPF"):
        hand_f = FilterTracker(OPF_2d if dims == 2 else OPF_3d, dims=dims)
    cam, cam_z, hand_z, radius = np.array([0.55, 0.0]), 0.8, 0.133, 0.096
    scale = cam_z / (cam_z - hand_z)
    hand = np.array([0.55, 0.0])
    est, info, hidden, tracking = [], [], [], False
    for k in range(n):
        if hand_f:
            pose = np.array([hand[0], hand[1], hand_z, 0, 0, 0])
            hand_f.step(pose + hand_noise[k], [])
        shadow = cam + (hand - cam) * scale
        hid = bool(np.linalg.norm(gt[k, :2] - shadow) < radius * scale)
        est.append(tracker.step(None if hid else meas[k], [hand_f.f] if hand_f else []))
        info.append(tracker.info())
        hidden.append(hid)
        # frame 0 is skipped: the filters have not converged yet
        tracking = tracking or (k > 5 and est[-1][1] <= 0.25)
        if tracking:
            vel = (est[-1][:2] - est[-11][:2]) / 10
            hand = hand - 0.1 * (hand - est[-1][:2]) + vel
    return gt, np.array(est), np.array(hidden), np.array(info, float)


def metrics(gt, est, hidden):
    d = min(est.shape[1], 3)
    et = np.linalg.norm(est[:, :d] - gt[:, :d], axis=1)
    out = {"t": et.mean(), "t_hid": et[hidden].mean() if hidden.any() else np.nan,
           "t_max": et[5:].max(), "hidden": int(hidden.sum())}
    if est.shape[1] == 6:
        er = np.linalg.norm(est[:, 3:] - gt[:, 3:], axis=1)
        geo = (Rotation.from_euler("xyz", est[:, 3:]).inv()
               * Rotation.from_euler("xyz", gt[:, 3:])).magnitude()
        out.update(r=er.mean(), r_hid=er[hidden].mean() if hidden.any() else np.nan,
                   geo=geo.mean(), geo_hid=geo[hidden].mean() if hidden.any() else np.nan)
    return out
