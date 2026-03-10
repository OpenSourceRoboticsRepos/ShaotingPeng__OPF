import numpy as np
from scipy.stats import norm
import cv2
import utils
import transforms3d as t3d
import pybullet as pb
from math import pi


class OPF_3d:
    """3D Object Permanence Filter with 6-DoF tracking (position + orientation).

    Extends a particle filter with object permanence reasoning: when an object
    is occluded, a virtual measurement is generated via the Dynamic Module
    (polynomial extrapolation for moving objects) or the Occluder Module
    (nearest-occluder proximity for static objects).

    Args:
        num_particles: Number of particles.
        name: Human-readable name for this filter instance.
        objid: Object identifier (e.g. PyBullet body ID).
    """

    def __init__(self, num_particles=5000, name=None, objid=None):
        self.name = name
        self.objid = objid
        self.num_particles = num_particles

        self.particles = np.random.uniform(-1, 1, size=(self.num_particles, 3))
        self.particles1 = np.random.uniform(-3, 3, size=(self.num_particles, 3))
        self.weights = np.ones(self.num_particles) / self.num_particles
        self.weights1 = np.ones(self.num_particles) / self.num_particles
        self.indexes = None
        self.indexes1 = None

        self.R = 0.1   # position measurement noise std
        self.R1 = 0.1  # orientation measurement noise std

        self.curr_pos = np.average(self.particles, weights=self.weights, axis=0)
        self.curr_pos1 = np.average(self.particles1, weights=self.weights1, axis=0)
        self.cov = np.cov(self.particles[:, :2].T, aweights=self.weights)

        self.trajectory = [np.zeros(6), np.zeros(6)]
        self.gt_pos = [np.zeros(6), np.zeros(6)]
        self.future_pred = []
        self.cov_list = []

        self.dyn_thresh = 0.01  # minimum displacement over last 10 steps to classify as moving
        self.hidden_factor = 1  # scales uncertainty during occlusion
        self.hidden_count = 0
        self.static = 0         # 0 = moving, 1 = static

    def predict(self):
        """Propagate particles forward using the estimated velocity."""
        noise_std = 0.1
        vec = (self.trajectory[-1] - self.trajectory[-2]) / 5
        for i in range(3):
            self.particles[:, i] += vec[i] + np.random.randn(self.num_particles) * noise_std
            self.particles1[:, i] += vec[i] + np.random.randn(self.num_particles) * noise_std

    def update(self, measurement, hidden=0):
        """Weight particles by Gaussian likelihood of the measurement.

        Args:
            measurement: Array [x, y, z, roll, pitch, yaw].
            hidden: If 1, skip resetting occlusion state (called internally by OP_update).
        """
        self.weights.fill(1.)
        dist = np.linalg.norm(self.particles - measurement[:3], axis=1)
        dist1 = np.linalg.norm(self.particles1 - measurement[3:], axis=1)

        self.weights *= norm(dist, self.R).pdf(0)
        self.weights += 1.e-300
        self.weights /= self.weights.sum()

        self.weights1 *= norm(dist1, self.R1).pdf(0)
        self.weights1 += 1.e-300
        self.weights1 /= self.weights1.sum()

        self.curr_pos = np.average(self.particles, weights=self.weights, axis=0)
        self.curr_pos1 = np.average(self.particles1, weights=self.weights1, axis=0)
        self.cov = np.cov(self.particles[:, :2].T, aweights=self.weights)
        self.trajectory.append(np.hstack((self.curr_pos, self.curr_pos1)))

        if not hidden:
            self.hidden_factor = 1
            self.static = 0
            self.hidden_count = 0

    def OP_update(self, occluders):
        """Object permanence update when the object is occluded.

        Applies the Dynamic Module if the object was moving, otherwise applies
        the Occluder Module. Then calls update() with the resulting virtual measurement.

        Args:
            occluders: List of visible OPF_3d instances (candidate occluders).
        """
        recent_disp = np.linalg.norm(self.trajectory[-10][:3] - self.trajectory[-1][:3])

        if recent_disp > self.dyn_thresh and not self.static:
            # Dynamic Module: extrapolate trajectory with polynomial fit
            self.static = 0
            if self.hidden_factor == 1:
                self.future_pred = []
                self.hidden_count = 0

                time_steps = np.arange(50)
                traj = np.array(self.trajectory[-50:])
                x, y, z = traj[:, 0], traj[:, 1], traj[:, 2]

                px_fit = np.polynomial.polynomial.Polynomial.fit(time_steps, x, 1).convert().coef
                py_fit = np.polynomial.polynomial.Polynomial.fit(time_steps, y, 1).convert().coef
                pz_fit = np.polynomial.polynomial.Polynomial.fit(time_steps, z, 1).convert().coef

                euler_angles = traj[:, 3:]
                axis, angle = [], []
                prev_ax0 = None
                for eangle in euler_angles:
                    axangle = pb.getAxisAngleFromQuaternion(pb.getQuaternionFromEuler(eangle))
                    ax, ang = np.array(axangle[0]), axangle[1]
                    if prev_ax0 is not None and (round(ax[0] - prev_ax0) != 0 or round(ax[0] - axis[-1][0]) != 0):
                        axis.append(-ax)
                        angle.append(4 * pi - ang)
                    else:
                        axis.append(ax)
                        angle.append(ang)
                    prev_ax0 = ax[0]

                axis = np.array(axis)
                angle = np.array(angle)
                mean_axis = np.mean(axis, axis=0)
                mean_angle = np.mean(angle[1:] - angle[:-1])

                for i in range(51, 1001):
                    px = px_fit[0] + px_fit[1] * i
                    py = py_fit[0] + py_fit[1] * i
                    pz = pz_fit[0] + pz_fit[1] * i
                    wx, wy, wz = t3d.euler.axangle2euler(mean_axis, mean_angle)
                    self.future_pred.append(np.array([px, py, pz, wx, wy, wz]))

            hidden_scale = 2 * np.linalg.norm(self.future_pred[0] - self.future_pred[1])
            self.hidden_factor += hidden_scale
            self.hidden_count += 1
            self.update(self.future_pred[self.hidden_count], hidden=1)

        else:
            # Occluder Module: use nearest occluder's position as virtual measurement
            self.static = 1
            dists = [utils.bhattacharyya(occ.curr_pos[:2], occ.cov, self.trajectory[-1][:2], self.cov)
                     for occ in occluders]
            occluder = occluders[np.argmin(dists)]
            vir_meas = np.hstack((occluder.curr_pos, self.curr_pos1))
            self.update(vir_meas, hidden=1)
            self.hidden_factor *= 1.013

    def systematic_resample(self):
        """Systematic resampling for both position and orientation particles."""
        N = self.num_particles
        positions = (np.arange(N) + np.random.random()) / N

        self.indexes = np.zeros(N, 'i')
        cumsum = np.cumsum(self.weights)
        i, j = 0, 0
        while i < N and j < N:
            if positions[i] < cumsum[j]:
                self.indexes[i] = j
                i += 1
            else:
                j += 1

        self.indexes1 = np.zeros(N, 'i')
        cumsum1 = np.cumsum(self.weights1)
        i, j = 0, 0
        while i < N and j < N:
            if positions[i] < cumsum1[j]:
                self.indexes1[i] = j
                i += 1
            else:
                j += 1

    def resample_from_index(self):
        """Apply resampling indexes computed by systematic_resample()."""
        self.particles[:] = self.particles[self.indexes]
        self.weights[:] = self.weights[self.indexes]
        self.weights /= self.weights.sum()

        self.particles1[:] = self.particles1[self.indexes1]
        self.weights1[:] = self.weights1[self.indexes1]
        self.weights1 /= self.weights1.sum()

    def plot(self, image, projectionMatrix, viewMatrix, plot_gt=False, scale=12):
        """Draw the filter estimate and uncertainty ellipse onto an image.

        Args:
            image: OpenCV image array to draw on.
            projectionMatrix: PyBullet projection matrix.
            viewMatrix: PyBullet view matrix.
            plot_gt: If True, also draw the ground-truth trajectory.
            scale: Pixel scale factor for world-to-camera projection.
        """
        if plot_gt and len(self.gt_pos) > 3:
            for i in range(2, len(self.gt_pos) - 1):
                c0 = utils.world2Camera(projectionMatrix, viewMatrix, self.gt_pos[i][:3], scale=scale)
                c1 = utils.world2Camera(projectionMatrix, viewMatrix, self.gt_pos[i + 1][:3], scale=scale)
                cv2.line(image, c0, c1, (255, 0, 255), 1)

        vals, vecs = np.linalg.eigh(5.9915 * self.cov)
        alpha = np.arctan2(vecs[1, 1], vecs[1, 0]) if vals[1] >= vals[0] else np.arctan2(vecs[0, 1], vecs[0, 0])
        mean = np.average(self.particles, weights=self.weights, axis=0)
        var = np.average((self.particles - mean) ** 2, weights=self.weights, axis=0)
        axs = (int(np.exp(self.hidden_factor) * np.sqrt(var[0]) * 2),
               int(self.hidden_factor * np.sqrt(var[1]) * 2))
        angle = int(180. * alpha / np.pi)

        color = (0, 255, 255) if self.hidden_factor == 1 else (0, 255, 0)
        if plot_gt:
            self.cov_list.append(np.exp(self.hidden_factor) * np.sqrt(var[0]) * 2)
            for i in range(5, len(self.trajectory) - 1):
                c0 = utils.world2Camera(projectionMatrix, viewMatrix, self.trajectory[i][:3], scale=scale)
                c1 = utils.world2Camera(projectionMatrix, viewMatrix, self.trajectory[i + 1][:3], scale=scale)
                cv2.line(image, c0, c1, color, 1)

        mean_coord = utils.world2Camera(projectionMatrix, viewMatrix, mean[:3], scale=scale)
        cv2.ellipse(image, tuple(mean_coord[:2]), axs, angle, 0, 360, color, 1)

        quat = pb.getQuaternionFromEuler(self.curr_pos1)
        R = np.array(pb.getMatrixFromQuaternion(quat)).reshape((3, 3))
        axis_length = 30
        cv2.line(image, mean_coord,
                 (mean_coord[0] + int(axis_length * R[1, 0]), mean_coord[1] + int(axis_length * R[0, 0])),
                 (255, 0, 0), 2)
        cv2.line(image, mean_coord,
                 (mean_coord[0] + int(axis_length * R[1, 1]), mean_coord[1] + int(axis_length * R[0, 1])),
                 (0, 255, 0), 2)
        cv2.line(image, mean_coord,
                 (mean_coord[0] + int(axis_length * R[1, 2]), mean_coord[1] + int(axis_length * R[0, 2])),
                 (0, 0, 255), 2)

        cv2.imwrite('temp_frame_cv2.png', image)


class PF_3d:
    """Standard 3D Particle Filter baseline (no object permanence).

    Identical interface to OPF_3d. OP_update() simply holds the last known
    state, making this a direct ablation baseline.

    Args:
        num_particles: Number of particles.
        name: Human-readable name for this filter instance.
        objid: Object identifier (e.g. PyBullet body ID).
    """

    def __init__(self, num_particles=1000, name=None, objid=None):
        self.name = name
        self.objid = objid
        self.num_particles = num_particles

        self.particles = np.random.uniform(-1, 1, size=(self.num_particles, 3))
        self.particles1 = np.random.uniform(-1, 1, size=(self.num_particles, 3))
        self.weights = np.ones(self.num_particles) / self.num_particles
        self.weights1 = np.ones(self.num_particles) / self.num_particles
        self.indexes = None
        self.indexes1 = None

        self.R = 0.1
        self.R1 = 0.1

        self.curr_pos = np.average(self.particles, weights=self.weights, axis=0)
        self.curr_pos1 = np.average(self.particles1, weights=self.weights1, axis=0)
        self.cov = np.cov(self.particles.T, aweights=self.weights)

        self.trajectory = [np.zeros(6), np.zeros(6)]
        self.gt_pos = [np.zeros(6), np.zeros(6)]
        self.cov_list = []

        self.dyn_thresh = 0.03
        self.hidden_factor = 1
        self.static = 0

    def predict(self):
        """Propagate particles forward using the estimated velocity."""
        noise_std = 0.1
        vec = (self.trajectory[-1] - self.trajectory[-2]) / 5
        for i in range(3):
            self.particles[:, i] += vec[i] + np.random.randn(self.num_particles) * noise_std
            self.particles1[:, i] += vec[i] + np.random.randn(self.num_particles) * noise_std

    def update(self, measurement, hidden=0):
        """Weight particles by Gaussian likelihood of the measurement.

        Args:
            measurement: Array [x, y, z, roll, pitch, yaw].
            hidden: If 1, skip resetting occlusion state.
        """
        self.weights.fill(1.)
        dist = np.linalg.norm(self.particles - measurement[:3], axis=1)
        dist1 = np.linalg.norm(self.particles1 - measurement[3:], axis=1)

        self.weights *= norm(dist, self.R).pdf(0)
        self.weights += 1.e-300
        self.weights /= self.weights.sum()

        self.weights1 *= norm(dist1, self.R1).pdf(0)
        self.weights1 += 1.e-300
        self.weights1 /= self.weights1.sum()

        self.curr_pos = np.average(self.particles, weights=self.weights, axis=0)
        self.curr_pos1 = np.average(self.particles1, weights=self.weights1, axis=0)
        self.cov = np.cov(self.particles.T, aweights=self.weights)
        self.trajectory.append(np.hstack((self.curr_pos, self.curr_pos1)))

        if not hidden:
            self.hidden_factor = 1
            self.static = 0

    def OP_update(self, _occluders=None):
        """Hold the last known state (no object permanence reasoning)."""
        self.trajectory.append(np.hstack((self.curr_pos, self.curr_pos1)))

    def systematic_resample(self):
        """Systematic resampling for both position and orientation particles."""
        N = self.num_particles
        positions = (np.arange(N) + np.random.random()) / N

        self.indexes = np.zeros(N, 'i')
        cumsum = np.cumsum(self.weights)
        i, j = 0, 0
        while i < N and j < N:
            if positions[i] < cumsum[j]:
                self.indexes[i] = j
                i += 1
            else:
                j += 1

        self.indexes1 = np.zeros(N, 'i')
        cumsum1 = np.cumsum(self.weights1)
        i, j = 0, 0
        while i < N and j < N:
            if positions[i] < cumsum1[j]:
                self.indexes1[i] = j
                i += 1
            else:
                j += 1

    def resample_from_index(self):
        """Apply resampling indexes computed by systematic_resample()."""
        self.particles[:] = self.particles[self.indexes]
        self.weights[:] = self.weights[self.indexes]
        self.weights /= self.weights.sum()

        self.particles1[:] = self.particles1[self.indexes1]
        self.weights1[:] = self.weights1[self.indexes1]
        self.weights1 /= self.weights1.sum()

    def plot(self, image, projectionMatrix, viewMatrix, plot_gt=False, scale=12):
        """Draw the filter estimate onto an image.

        Args:
            image: OpenCV image array to draw on.
            projectionMatrix: PyBullet projection matrix.
            viewMatrix: PyBullet view matrix.
            plot_gt: If True, also draw the ground-truth trajectory.
            scale: Pixel scale factor for world-to-camera projection.
        """
        if plot_gt and len(self.gt_pos) > 3:
            for i in range(2, len(self.gt_pos) - 1):
                c0 = utils.world2Camera(projectionMatrix, viewMatrix, self.gt_pos[i][:3], scale=scale)
                c1 = utils.world2Camera(projectionMatrix, viewMatrix, self.gt_pos[i + 1][:3], scale=scale)
                cv2.line(image, c0, c1, (255, 0, 255), 1)

        mean = np.average(self.particles, weights=self.weights, axis=0)
        color = (0, 255, 255) if self.hidden_factor == 1 else (0, 255, 0)

        if plot_gt:
            for i in range(5, len(self.trajectory) - 1):
                c0 = utils.world2Camera(projectionMatrix, viewMatrix, self.trajectory[i][:3], scale=scale)
                c1 = utils.world2Camera(projectionMatrix, viewMatrix, self.trajectory[i + 1][:3], scale=scale)
                cv2.line(image, c0, c1, color, 1)

        mean_coord = utils.world2Camera(projectionMatrix, viewMatrix, mean[:3], scale=scale)

        quat = pb.getQuaternionFromEuler(self.curr_pos1)
        R = np.array(pb.getMatrixFromQuaternion(quat)).reshape((3, 3))
        axis_length = 30
        cv2.line(image, mean_coord,
                 (mean_coord[0] + int(axis_length * R[1, 0]), mean_coord[1] + int(axis_length * R[0, 0])),
                 (255, 0, 0), 2)
        cv2.line(image, mean_coord,
                 (mean_coord[0] + int(axis_length * R[1, 1]), mean_coord[1] + int(axis_length * R[0, 1])),
                 (0, 255, 0), 2)
        cv2.line(image, mean_coord,
                 (mean_coord[0] + int(axis_length * R[1, 2]), mean_coord[1] + int(axis_length * R[0, 2])),
                 (0, 0, 255), 2)

        cv2.imwrite('temp_frame_cv2.png', image)


class OPF_2d:
    """2D Object Permanence Filter (position only).

    Tracks objects in the XY plane using the same Dynamic/Occluder module
    logic as OPF_3d, without orientation tracking.

    Args:
        num_particles: Number of particles.
        name: Human-readable name for this filter instance.
        objid: Object identifier.
    """

    def __init__(self, num_particles=5000, name=None, objid=None):
        self.name = name
        self.objid = objid
        self.num_particles = num_particles

        self.particles = np.random.uniform(-1, 1, size=(self.num_particles, 2))
        self.weights = np.ones(self.num_particles) / self.num_particles
        self.indexes = None

        self.R = 0.05

        self.curr_pos = np.average(self.particles, weights=self.weights, axis=0)
        self.cov = np.cov(self.particles.T, aweights=self.weights)

        self.trajectory = [np.zeros(2), np.zeros(2)]
        self.gt_pos = [np.zeros(2), np.zeros(2)]

        self.dyn_thresh = 0.03
        self.hidden_factor = 1
        self.static = 0

    def predict(self):
        """Propagate particles forward using the estimated velocity."""
        noise_std = 0.1
        vec = (self.trajectory[-1] - self.trajectory[-2]) / 5
        self.particles[:, 0] += vec[0] + np.random.randn(self.num_particles) * noise_std
        self.particles[:, 1] += vec[1] + np.random.randn(self.num_particles) * noise_std

    def update(self, measurement, hidden=0):
        """Weight particles by Gaussian likelihood of the measurement.

        Args:
            measurement: Array [x, y].
            hidden: If 1, skip resetting occlusion state.
        """
        self.weights.fill(1.)
        dist = np.linalg.norm(self.particles - measurement, axis=1)

        self.weights *= norm(dist, self.R).pdf(0)
        self.weights += 1.e-300
        self.weights /= self.weights.sum()

        self.curr_pos = np.average(self.particles, weights=self.weights, axis=0)
        self.cov = np.cov(self.particles.T, aweights=self.weights)
        self.trajectory.append(self.curr_pos.copy())

        if not hidden:
            self.hidden_factor = 1
            self.static = 0

    def OP_update(self, occluders):
        """Object permanence update when the object is occluded.

        Args:
            occluders: List of visible OPF_2d instances (candidate occluders).
        """
        recent_disp = np.linalg.norm(self.trajectory[-10] - self.trajectory[-1])

        if recent_disp > self.dyn_thresh and not self.static:
            # Dynamic Module: extrapolate with linear polynomial fit
            self.static = 0
            time_steps = np.arange(50)
            traj = np.array(self.trajectory[-50:])

            px_fit = np.polynomial.polynomial.Polynomial.fit(time_steps, traj[:, 0], 1).convert().coef
            py_fit = np.polynomial.polynomial.Polynomial.fit(time_steps, traj[:, 1], 1).convert().coef
            px = px_fit[0] + px_fit[1] * 51
            py = py_fit[0] + py_fit[1] * 51

            hidden_scale = 7 * np.linalg.norm([px_fit[1], py_fit[1]])
            self.hidden_factor *= (1 + hidden_scale)
            self.update(np.array([px, py]), hidden=1)

        else:
            # Occluder Module: use nearest occluder's position as virtual measurement
            self.static = 1
            dists = [utils.bhattacharyya(occ.curr_pos, occ.cov, self.trajectory[-1], self.cov)
                     for occ in occluders]
            occluder = occluders[np.argmin(dists)]
            self.update(occluder.curr_pos, hidden=1)
            self.hidden_factor *= 1.02

    def systematic_resample(self):
        """Systematic resampling."""
        N = self.num_particles
        positions = (np.arange(N) + np.random.random()) / N

        self.indexes = np.zeros(N, 'i')
        cumsum = np.cumsum(self.weights)
        i, j = 0, 0
        while i < N and j < N:
            if positions[i] < cumsum[j]:
                self.indexes[i] = j
                i += 1
            else:
                j += 1

    def resample_from_index(self):
        """Apply resampling indexes computed by systematic_resample()."""
        self.particles[:] = self.particles[self.indexes]
        self.weights[:] = self.weights[self.indexes]
        self.weights /= self.weights.sum()

    def plot(self, image, projectionMatrix, viewMatrix, plot_gt=False):
        """Draw the filter estimate and uncertainty ellipse onto an image.

        Args:
            image: OpenCV image array to draw on.
            projectionMatrix: PyBullet projection matrix.
            viewMatrix: PyBullet view matrix.
            plot_gt: If True, also draw the ground-truth trajectory.
        """
        if plot_gt and len(self.gt_pos) > 3:
            for i in range(2, len(self.gt_pos) - 1):
                c0 = utils.world2Camera(projectionMatrix, viewMatrix, np.append(self.gt_pos[i], 0.08))
                c1 = utils.world2Camera(projectionMatrix, viewMatrix, np.append(self.gt_pos[i + 1], 0.08))
                cv2.line(image, c0, c1, (255, 0, 255), 1)

        vals, vecs = np.linalg.eigh(5.9915 * self.cov)
        alpha = np.arctan2(vecs[1, 1], vecs[1, 0]) if vals[1] >= vals[0] else np.arctan2(vecs[0, 1], vecs[0, 0])
        mean = np.average(self.particles, weights=self.weights, axis=0)
        var = np.average((self.particles - mean) ** 2, weights=self.weights, axis=0)
        axs = (int(self.hidden_factor * np.sqrt(var[0]) * 500),
               int(self.hidden_factor * np.sqrt(var[1]) * 500))
        angle = int(180. * alpha / np.pi)

        color = (0, 255, 255) if self.hidden_factor == 1 else (0, 255, 0)
        for i in range(2, len(self.trajectory) - 1):
            c0 = utils.world2Camera(projectionMatrix, viewMatrix, np.append(self.trajectory[i], 0.08))
            c1 = utils.world2Camera(projectionMatrix, viewMatrix, np.append(self.trajectory[i + 1], 0.08))
            cv2.line(image, c0, c1, color, 1)

        camera_coord = utils.world2Camera(projectionMatrix, viewMatrix, np.append(mean, 0.08))
        cv2.ellipse(image, tuple(camera_coord), axs, angle, 0, 360, color, 1)
        cv2.imwrite('temp_frame_cv2.png', image)
