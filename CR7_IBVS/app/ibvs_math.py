"""Simulator-independent image-based visual servo control."""
import numpy as np


def interaction_matrix(normalized, depth):
    rows = []
    for x, y in normalized:
        rows.extend([
            [-1 / depth, 0, x / depth, x*y, -(1+x*x), y],
            [0, -1 / depth, y / depth, 1+y*y, -x*y, -x],
        ])
    return np.asarray(rows)


def downward_velocity(rotation, jacobian, image_jacobian, error, gain, damping, error_rate=None, kd=0.0):
    down_local = rotation.T @ [0., 0., -1.]
    desired_omega = 3. * np.cross([0., 0., 1.], down_local)[:2]
    constraint = jacobian[3:5]
    count = jacobian.shape[1]
    system = np.block([
        [image_jacobian.T @ image_jacobian + damping**2 * np.eye(count), constraint.T],
        [constraint, np.zeros((2, 2))],
    ])
    feedback = gain * error
    if error_rate is not None:
        feedback = feedback + kd * error_rate
    rhs = np.r_[-image_jacobian.T @ feedback, desired_omega]
    return np.linalg.lstsq(system, rhs, rcond=None)[0][:count]
