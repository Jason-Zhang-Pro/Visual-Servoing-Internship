"""相机光轴深度控制，与二维码图像缩放任务分离。"""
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
    # 从图像任务中去掉角点整体缩放分量。
    # 该缩放方向改由独立深度反馈控制。
    radial = (features.reshape(-1, 2) - features.reshape(-1, 2).mean(axis=0)).ravel()
    projector = np.eye(len(error)) - np.outer(radial, radial) / max(radial @ radial, 1e-12)
    matrix = projector @ interaction @ jacobian
    feedback = projector @ (settings['gain'] * error + settings.get('kd', 0.) * rate)
    down_local = rotation.T @ [0., 0., -1.]
    omega = 3. * np.cross([0., 0., 1.], down_local)[:2]
    # 相机沿光轴正向运动会减小目标深度：深度变化率约为负光轴速度。
    # 上述关系针对正对的静止目标；倾斜或目标运动会引入耦合。
    # 对测得的深度求导，避免目标距离变化造成微分突变。
    vz = np.clip(settings['depth_gain_s_inv'] * (depth - target_depth)
                 + settings.get('depth_kd', 0.0) * depth_rate,
                 -settings['max_depth_speed_m_s'], settings['max_depth_speed_m_s'])
    # 先按特征长度缩放平移行，再评估运动能力退化。
    scaled = jacobian.copy()
    scaled[:3] /= settings['singularity_length_m']
    sigma = float(np.linalg.svd(scaled, compute_uv=False)[-1])
    proximity = np.clip(1. - sigma / settings['singularity_sigma_threshold'], 0., 1.)
    damping = settings['damping'] + settings['singularity_extra_damping'] * proximity**2
    count = jacobian.shape[1]
    # 深度与倾斜软任务允许暂时偏离，以便脱离奇异区域。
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
    # 使用可让步的软偏置，不将肘部分支锁在固定角度。
    # 六轴机械臂通常没有额外自由度同时严格满足完整任务和避奇异。
    if avoidance_velocity is not None and proximity > 0:
        weight = settings['singularity_avoidance_weight'] * proximity
        system = np.vstack((system, weight * np.eye(count)))
        rhs = np.r_[rhs, weight * np.asarray(avoidance_velocity)]
    result = lsq_linear(system, rhs, bounds=(lower, upper), tol=1e-8, max_iter=100)
    if not result.success or not np.all(np.isfinite(result.x)):
        raise ValueError('有界速度优化未收敛')
    return result.x
