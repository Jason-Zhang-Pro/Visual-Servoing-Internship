"""Camera-optical Z control separated from the QR image-scale objective."""
import math
import numpy as np
from scipy.optimize import lsq_linear


def lowpass_depth(previous, measured, dt, tau):
    if previous is None or dt <= 0 or dt > .2:
        return float(measured)
    alpha = -math.expm1(-dt / tau) if tau > 0 else 1.
    return float(previous + alpha * (measured - previous))


def decoupled_velocity(rotation, jacobian, interaction, features, error,
                       rate, depth, target_depth, settings, depth_rate=0.0, q=None, bounds=None, avoidance_velocity=None):
    # Remove uniform expansion/contraction of the corners from the image task.
    # Its one-dimensional scale direction is now controlled by depth feedback.
    radial = (features.reshape(-1, 2) - features.reshape(-1, 2).mean(axis=0)).ravel()
    projector = np.eye(len(error)) - np.outer(radial, radial) / max(radial @ radial, 1e-12)
    matrix = projector @ interaction @ jacobian
    feedback = projector @ (settings['gain'] * error + settings.get('kd', 0.) * rate)
    down_local = rotation.T @ [0., 0., -1.]
    omega = 3. * np.cross([0., 0., 1.], down_local)[:2]
    # Positive optical-Z camera velocity decreases target depth: dZ/dt = -vz
    # for an aligned stationary target. Tilt/target motion introduce coupling.
    # Derivative on measured depth avoids a kick when target depth changes.
    vz = np.clip(settings['depth_gain_s_inv'] * (depth - target_depth)
                 + settings.get('depth_kd', 0.0) * depth_rate,
                 -settings['max_depth_speed_m_s'], settings['max_depth_speed_m_s'])
    # Scale translation rows by a characteristic length before assessing rank.
    scaled = jacobian.copy()
    scaled[:3] /= settings['singularity_length_m']
    sigma = float(np.linalg.svd(scaled, compute_uv=False)[-1])
    proximity = np.clip(1. - sigma / settings['singularity_sigma_threshold'], 0., 1.)
    damping = settings['damping'] + settings['singularity_extra_damping'] * proximity**2
    count = jacobian.shape[1]
    # Soft depth/tilt tasks permit a temporary deviation to leave a singularity.
    depth_weight = settings['depth_task_weight']
    tilt_weight = settings['tilt_task_weight']
    system = np.vstack((matrix, depth_weight * jacobian[2:3],
                        tilt_weight * jacobian[3:5], damping * np.eye(count)))
    rhs = np.r_[-feedback, depth_weight * vz, tilt_weight * omega, np.zeros(count)]
    if q is None:
        lower = np.full(count, -settings['max_joint_speed_rad_s'])
        upper = -lower
    else:
        lower, upper = (np.array(bound, dtype=float, copy=True) for bound in bounds)
    # A soft preference can yield to the task; never lock an elbow branch at a
    # fixed angle. A 6R arm generally has no spare DOF for exact task + avoidance.
    if avoidance_velocity is not None and proximity > 0:
        weight = settings['singularity_avoidance_weight'] * proximity
        system = np.vstack((system, weight * np.eye(count)))
        rhs = np.r_[rhs, weight * np.asarray(avoidance_velocity)]
    result = lsq_linear(system, rhs, bounds=(lower, upper), tol=1e-8, max_iter=100)
    if not result.success or not np.all(np.isfinite(result.x)):
        raise ValueError('Bounded velocity optimization did not converge')
    return result.x
