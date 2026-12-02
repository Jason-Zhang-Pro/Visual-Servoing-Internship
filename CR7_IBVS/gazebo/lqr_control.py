"""局部连续时间运动学线性二次调节器，不含关节动力学。

状态包括归一化图像中心、深度误差、偏航与朝下倾斜；输入为相机线速度及角速度。
线性化假设目标静止、居中且正对相机。饱和、滤波及关节分配不在该模型内，
因此局部极点稳定不代表完整仿真系统稳定。"""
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
            raise ValueError('状态和输入权重都必须包含六个正对角元素')
        a = np.zeros((6, 6))
        p = solve_continuous_are(a, self.b, np.diag(q), np.diag(r))
        self.k = np.linalg.solve(np.diag(r), self.b.T @ p)

    def camera_velocity(self, features, depth, yaw, rotation):
        down_local = rotation.T @ np.array([0., 0., -1.])
        tilt = np.cross([0., 0., 1.], down_local)[:2]
        state = np.r_[features.reshape(-1, 2).mean(axis=0),
                      depth-self.target_depth, np.arctan2(np.sin(yaw), np.cos(yaw)), tilt]
        velocity = -self.k @ state
        # 饱和时整体缩放，保持反馈计算得到的运动方向。
        caps = np.array(self.settings['lqr_camera_speed_caps'], dtype=float, copy=True)
        if caps.shape != (6,) or np.any(caps <= 0):
            raise ValueError('相机速度上限必须包含六个正值')
        # 只提高大误差时的平移速度上限，反馈增益保持不变。
        # 近目标区域不加速，使用平滑过渡避免限速突变。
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
        # 使用同一特征长度归一化平移与旋转残差。
        weights = np.array([1/self.settings['singularity_length_m']]*3 + [1.]*3)
        system = np.vstack((weights[:, None]*jacobian, damping*np.eye(jacobian.shape[1])))
        rhs = np.r_[weights*velocity, np.zeros(jacobian.shape[1])]
        if proximity > 0:
            weight = self.settings['singularity_avoidance_weight']*proximity
            system = np.vstack((system, weight*np.eye(jacobian.shape[1])))
            rhs = np.r_[rhs, weight*avoidance]
        result = lsq_linear(system, rhs, bounds=bounds, tol=1e-8, max_iter=100)
        if not result.success or not np.all(np.isfinite(result.x)):
            raise ValueError('线性二次调节器的关节速度分配失败')
        return result.x
