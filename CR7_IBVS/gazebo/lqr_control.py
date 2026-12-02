"""Local continuous-time kinematic LQR; not joint-dynamics optimal control.

State: normalized image-center XY, PnP depth error (m), image yaw (rad),
and downward-axis tilt error XY. Input: camera-local linear/angular velocity.
The fixed linearization assumes a stationary, centered, frontoparallel target
at the desired depth. Saturation, joint allocation and filtering lie outside
that model, so its local stability result does not guarantee Gazebo stability.
"""
import numpy as np
from scipy.linalg import solve_continuous_are
from scipy.optimize import lsq_linear


class KinematicLQR:
    def __init__(self, target_depth, settings):
        self.target_depth = target_depth
        self.settings = settings
        self.b = np.zeros((6, 6))
        self.b[0, [0, 4]] = [-1 / target_depth, -1]
        self.b[1, [1, 3]] = [-1 / target_depth, 1]
        self.b[2, 2] = -1
        self.b[3, 5] = -1
        self.b[4, 3] = -1
        self.b[5, 4] = -1
        q = np.asarray(settings['lqr_q_diag'], dtype=float)
        r = np.asarray(settings['lqr_r_diag'], dtype=float)
        if q.shape != (6,) or r.shape != (6,) or np.any(q <= 0) or np.any(r <= 0):
            raise ValueError('LQR requires six positive Q and R diagonal weights')
        a = np.zeros((6, 6))
        p = solve_continuous_are(a, self.b, np.diag(q), np.diag(r))
        self.k = np.linalg.solve(np.diag(r), self.b.T @ p)

    def camera_velocity(self, features, depth, yaw, rotation):
        down_local = rotation.T @ np.array([0., 0., -1.])
        tilt = np.cross([0., 0., 1.], down_local)[:2]
        state = np.r_[features.reshape(-1, 2).mean(axis=0),
                      depth-self.target_depth, np.arctan2(np.sin(yaw), np.cos(yaw)), tilt]
        velocity = -self.k @ state
        # Uniform scaling preserves LQR's chosen direction under saturation.
        caps = np.array(self.settings['lqr_camera_speed_caps'], dtype=float, copy=True)
        if caps.shape != (6,) or np.any(caps <= 0):
            raise ValueError('LQR camera speed caps must be six positive values')
        # Raise only far-field translation limits; retain the original LQR K.
        # No boost inside the near-error band; smoothstep avoids a speed jump.
        ratio = max(np.linalg.norm(state[:2]) / self.settings['lqr_near_center_normalized'],
                    abs(state[2]) / self.settings['lqr_near_depth_error_m'])
        blend = float(np.clip(ratio - 1., 0., 1.))
        blend = blend * blend * (3. - 2. * blend)
        caps[:3] *= 1. + (self.settings['lqr_far_speed_multiplier'] - 1.) * blend
        velocity /= max(1., float(np.max(np.abs(velocity)/caps)))
        return velocity

    def joints(self, features, depth, yaw, rotation, jacobian, bounds, avoidance):
        velocity = self.camera_velocity(features, depth, yaw, rotation)
        scaled = jacobian.copy()
        scaled[:3] /= self.settings['singularity_length_m']
        sigma = np.linalg.svd(scaled, compute_uv=False)[-1]
        proximity = np.clip(1.-sigma/self.settings['singularity_sigma_threshold'], 0., 1.)
        damping = self.settings['damping'] + self.settings['singularity_extra_damping']*proximity**2
        # Translation/rotation residuals are normalized by the same length scale.
        weights = np.array([1/self.settings['singularity_length_m']]*3 + [1.]*3)
        system = np.vstack((weights[:, None]*jacobian, damping*np.eye(jacobian.shape[1])))
        rhs = np.r_[weights*velocity, np.zeros(jacobian.shape[1])]
        if proximity > 0:
            weight = self.settings['singularity_avoidance_weight']*proximity
            system = np.vstack((system, weight*np.eye(jacobian.shape[1])))
            rhs = np.r_[rhs, weight*avoidance]
        result = lsq_linear(system, rhs, bounds=bounds, tol=1e-8, max_iter=100)
        if not result.success or not np.all(np.isfinite(result.x)):
            raise ValueError('LQR joint allocation failed')
        return result.x
