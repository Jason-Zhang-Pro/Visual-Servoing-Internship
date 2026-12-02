"""ROS 2 IBVS for the Gazebo D415 camera and position-controlled CR7."""
import csv
import math
import time

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64

from app.ibvs_math import interaction_matrix
from .lqr_control import KinematicLQR
from .depth_control import decoupled_velocity, lowpass_depth
from app.qr_detection import decode_payload, detect_corners
from .model import NAMES, SETTINGS, TARGET, Robot
from .world import IMAGE, INFO, JOINTS

SYMBOL_SIZE = TARGET['card_size_m'] * TARGET['symbol_modules'] / (
    TARGET['symbol_modules'] + 2*TARGET['quiet_zone_modules'])
SQUARE = np.array([[-.5, -.5], [.5, -.5], [.5, .5], [-.5, .5]])
OBJECT_POINTS = np.pad(SQUARE * SYMBOL_SIZE, ((0, 0), (0, 1)))


def timestamp(message):
    stamp = message.header.stamp
    return stamp.sec + stamp.nanosec * 1e-9


def bgr_image(message):
    # Fortress's RGB camera publishes byte-packed sensor_msgs/Image.
    if message.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'Unexpected Gazebo image encoding {message.encoding}')
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    image = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
    if message.encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image.copy()


def feature_geometry(points, intrinsic, goal_depth):
    focal = np.diag(intrinsic)[:2]
    center = intrinsic[:2, 2]
    desired = center + SQUARE * (focal * SYMBOL_SIZE / goal_depth)
    valid, _, translation = cv2.solvePnP(OBJECT_POINTS, np.ascontiguousarray(points),
                                        intrinsic, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not valid or not 0.15 < translation[2, 0] < 2:
        raise ValueError('QR depth estimate outside the working range')
    return focal, center, desired, float(translation[2, 0])


class Servo(Node):
    def __init__(self, args, stream):
        super().__init__('cr7_gazebo_ibvs')
        self.args = args
        self.settings = SETTINGS['controller']
        self.control_mode = getattr(args, 'controller', 'pd')
        self.lqr = KinematicLQR(args.depth, self.settings) if self.control_mode == 'lqr' else None
        self.get_logger().info(f'Controller: {self.control_mode}')
        self.robot = Robot()
        self.detector = cv2.QRCodeDetector()
        self.q = None
        self.joint_stamp = None
        self.intrinsic = None
        self.last_stamp = None
        self.last_frame = None
        self.state = None
        self.last_status_log = -math.inf
        self.last_limit_log = -math.inf
        self.last_singularity_log = -math.inf
        self.elbow_sign = None
        self.verified = False
        self.finished = False
        self.converged = False
        self.frames = 0
        self.tracked = 0
        self.settled = 0
        self.previous_features = None
        self.feature_rate = np.zeros(8)
        self.filtered_velocity = np.zeros(len(NAMES))
        self.filtered_depth = None
        self.depth_rate = 0.0
        self.initial_rms = None
        self.final_rms = None
        self.started = time.monotonic()
        self.csv = csv.writer(stream)
        self.csv.writerow(['sim_time_s', 'state', 'rms_px', 'center_error_px',
                           'depth_m', 'yaw_deg', 'tilt_deg', *NAMES, 'filtered_depth_m', 'depth_rate_m_s'])
        self.outputs = [
            self.create_publisher(Float64, f'/cr7/{name}/position', 1) for name in NAMES
        ]
        self.create_subscription(JointState, JOINTS, self.joints, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, INFO, self.calibration, qos_profile_sensor_data)
        self.create_subscription(Image, IMAGE, self.image, qos_profile_sensor_data)
        self.create_timer(.25, self.watchdog)

    def joints(self, message):
        values = dict(zip(message.name, message.position))
        if all(name in values for name in NAMES):
            positions = np.asarray([values[name] for name in NAMES])
            if np.all(np.isfinite(positions)):
                self.q = positions
                self.joint_stamp = timestamp(message)

    def calibration(self, message):
        intrinsic = np.asarray(message.k).reshape(3, 3)
        if np.all(np.isfinite(intrinsic)) and min(intrinsic[0, 0], intrinsic[1, 1]) > 0:
            self.intrinsic = intrinsic

    def send(self, goal):
        for publisher, joint in zip(self.outputs, goal):
            publisher.publish(Float64(data=float(joint)))

    def change_state(self, state):
        if self.state == state:
            return
        self.state = state
        if state != 'TRACKING':
            self.previous_features = None
            self.feature_rate[:] = 0
            self.filtered_velocity[:] = 0
            if state in ('LOST', 'STALE', 'LIMIT'):
                self.filtered_depth = None
                self.depth_rate = 0.0
        if state in ('LOST', 'STALE'):
            self.get_logger().warning(state)
        if state in ('HOLD', 'LOST', 'LIMIT', 'STALE') and self.q is not None:
            self.send(self.q)

    def watchdog(self):
        now = time.monotonic()
        if self.last_frame is None and now - self.started > 35:
            self.get_logger().error('Startup timed out. Check camera, CameraInfo and joint-state topics.')
            self.finished = True
        elif self.last_frame is not None and now - self.last_frame > 2:
            self.verified = False
            self.settled = 0
            self.change_state('STALE')
        if self.args.duration and now - self.started >= self.args.duration:
            self.finished = True

    def image(self, message):
        if self.finished or self.q is None or self.intrinsic is None:
            return
        stamp = timestamp(message)
        if abs(stamp - self.joint_stamp) > .15:
            return
        dt = 1 / SETTINGS['camera']['fps'] if self.last_stamp is None else stamp - self.last_stamp
        if dt <= 0:
            return
        self.last_stamp = stamp
        self.last_frame = time.monotonic()
        self.frames += 1
        if self.args.mode == 'fixed' and self.frames >= self.settings['max_steps']:
            self.finished = True
        image = bgr_image(message)
        detected, points = detect_corners(self.detector, image)
        if not detected or (not self.verified and decode_payload(self.detector, image) != TARGET['payload']):
            if self.state != 'LOST':
                self.snapshot(image)
            self.lost(stamp)
            return
        self.verified = True
        points = points.reshape(4, 2).astype(float)
        try:
            focal, center, desired, depth = feature_geometry(points, self.intrinsic, self.args.depth)
        except (ValueError, cv2.error):
            self.lost(stamp)
            return
        previous_depth = self.filtered_depth
        self.filtered_depth = lowpass_depth(
            previous_depth, depth, dt, self.settings['depth_filter_tau_s'])
        if previous_depth is not None and 0 < dt <= .2:
            measured_rate = (self.filtered_depth - previous_depth) / dt
            self.depth_rate = lowpass_depth(
                self.depth_rate, measured_rate, dt,
                self.settings['depth_derivative_filter_tau_s'])
        else:
            self.depth_rate = 0.0
        _, rotation, jacobian = self.robot.camera(self.q)
        yaw = math.atan2(*(points[1] - points[0])[::-1])
        tilt = math.degrees(math.acos(np.clip(-rotation[2, 2], -1, 1)))
        rms = float(np.sqrt(np.mean((points - desired)**2)))
        center_error = float(np.linalg.norm(points.mean(axis=0) - center))
        if self.initial_rms is None:
            self.initial_rms = rms
        self.final_rms = rms
        self.tracked += 1
        tolerance = (.75, 3, .8) if self.state == 'HOLD' else (.5, 2, .5)
        if rms < tolerance[0] and center_error < tolerance[1] and abs(math.degrees(yaw)) < tolerance[2] and tilt < .2:
            self.settled += 1
            if self.settled >= 5:
                self.converged = True
                self.change_state('HOLD')
                self.finished = self.finished or self.args.mode == 'fixed'
        else:
            self.settled = 0
        if self.state != 'HOLD' or self.settled == 0:
            self.track(points, desired, focal, center, self.filtered_depth, yaw, rotation, jacobian, dt)
        self.csv.writerow([stamp, self.state, rms, center_error, depth, math.degrees(yaw), tilt, *self.q, self.filtered_depth, self.depth_rate])
        now = time.monotonic()
        if self.tracked == 1 or now - self.last_status_log >= 2. or self.finished:
            self.last_status_log = now
            self.get_logger().info(f'{self.state} | RMS {rms:.2f} px | depth {self.filtered_depth:.3f} m | tilt {tilt:.2f} deg')
            self.snapshot(image, points, desired)

    def snapshot(self, image, points=None, desired=None):
        if points is not None:
            for corners, color in ((points, (0, 70, 255)), (desired, (60, 220, 60))):
                cv2.polylines(image, [np.rint(corners).astype(np.int32)], True, color, 2)
        if not cv2.imwrite(str(self.args.output / 'camera.png'), image):
            self.get_logger().warning('Could not save camera.png')

    def lost(self, stamp):
        self.verified = False
        self.settled = 0
        self.change_state('LOST')
        self.csv.writerow([stamp, self.state, '', '', '', '', '', *self.q, '', ''])

    def track(self, points, desired, focal, center, depth, yaw, rotation, jacobian, dt):
        waypoint = desired
        if abs(yaw) > math.radians(8):
            angle = yaw - np.clip(yaw, -.18, .18)
            c, s = math.cos(angle), math.sin(angle)
            side = np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1).mean()
            waypoint = points.mean(axis=0) + side * SQUARE @ np.array([[c, s], [-s, c]])
        matrix = interaction_matrix((points - center)/focal, depth)
        features = ((points-center)/focal).ravel()
        # Differentiate measured corners, avoiding kicks when the yaw waypoint changes.
        if self.previous_features is not None and dt <= .2:
            raw_rate = (features-self.previous_features)/dt
            tau = self.settings.get('derivative_filter_tau_s', .1)
            alpha = dt/(tau+dt)
            self.feature_rate += alpha*(raw_rate-self.feature_rate)
        else:
            self.feature_rate[:] = 0
        self.previous_features = features.copy()
        dt = min(dt, .1)
        cap = np.minimum(self.robot.speed, self.settings['max_joint_speed_rad_s'])
        lower = np.maximum(-cap, (self.robot.lower + .011 - self.q) / dt)
        upper = np.minimum(cap, (self.robot.upper - .011 - self.q) / dt)
        if np.any(lower >= upper):
            self.change_state('LIMIT')
            now = time.monotonic()
            if now - self.last_limit_log >= 1.:
                self.get_logger().warning('LIMIT | No feasible velocity inside joint margins')
                self.last_limit_log = now
            return
        if self.elbow_sign is None:
            self.elbow_sign = -1. if self.q[2] < -.02 else 1.
        scaled = jacobian.copy()
        scaled[:3] /= self.settings['singularity_length_m']
        sigma = float(np.linalg.svd(scaled, compute_uv=False)[-1])
        avoidance = np.zeros(len(NAMES))
        if sigma < self.settings['singularity_sigma_threshold']:
            # Numerical gradient of the dimensionless minimum singular value.
            step = 1e-3
            gradient = np.zeros(len(NAMES))
            for index in range(len(NAMES)):
                offset = np.eye(len(NAMES))[index] * step
                values = []
                for trial in (self.q + offset, self.q - offset):
                    _, _, candidate = self.robot.camera(trial)
                    candidate[:3] /= self.settings['singularity_length_m']
                    values.append(np.linalg.svd(candidate, compute_uv=False)[-1])
                gradient[index] = (values[0] - values[1]) / (2 * step)
            norm = np.linalg.norm(gradient)
            if norm > 1e-6:
                avoidance = gradient / norm * self.settings['singularity_avoidance_speed_rad_s']
            elif abs(self.q[2]) < .02:
                # At the symmetric elbow singularity a central gradient can vanish.
                avoidance[2] = self.elbow_sign * self.settings['singularity_avoidance_speed_rad_s']
            now = time.monotonic()
            if now - self.last_singularity_log >= 5.:
                self.get_logger().warning(
                    f'SINGULARITY | sigma_min={sigma:.5f}, '
                    f'joint3={math.degrees(self.q[2]):.2f} deg; adaptive damping and soft avoidance active')
                self.last_singularity_log = now
        try:
            if self.lqr is not None:
                velocity = self.lqr.joints(features, depth, yaw, rotation, jacobian,
                                           (lower, upper), avoidance)
            else:
                velocity = decoupled_velocity(
                    rotation, jacobian, matrix, features, ((points-waypoint)/focal).ravel(),
                    self.feature_rate, depth, self.args.depth, self.settings,
                    depth_rate=self.depth_rate, q=self.q, bounds=(lower, upper),
                    avoidance_velocity=avoidance)
        except ValueError as exc:
            self.change_state('LIMIT')
            now = time.monotonic()
            if now - self.last_limit_log >= 1.:
                self.get_logger().warning(f'LIMIT | {exc}')
                self.last_limit_log = now
            return
        # Smooth bounded joint-velocity commands before integrating position.
        # Use actual sample spacing so filtering remains consistent across FPS.
        tau = self.settings.get('velocity_filter_tau_s', .15)
        alpha = -math.expm1(-dt / tau) if tau > 0 else 1.
        self.filtered_velocity += alpha * (velocity - self.filtered_velocity)
        # Reapply position/velocity bounds after filtering old commands.
        self.filtered_velocity = np.clip(self.filtered_velocity, lower, upper)
        velocity = self.filtered_velocity
        goal = self.q + velocity * dt
        limited = (goal < self.robot.lower + .01) | (goal > self.robot.upper - .01)
        if np.any(limited):
            self.change_state('LIMIT')
            now = time.monotonic()
            if now - self.last_limit_log >= 1.:
                details = []
                for index in np.flatnonzero(limited):
                    side = 'LOWER' if goal[index] < self.robot.lower[index] + .01 else 'UPPER'
                    details.append(
                        f'{NAMES[index]} {side}: current={math.degrees(self.q[index]):.2f} deg, '
                        f'goal={math.degrees(goal[index]):.2f} deg, '
                        f'range=[{math.degrees(self.robot.lower[index]):.2f}, '
                        f'{math.degrees(self.robot.upper[index]):.2f}] deg')
                self.get_logger().warning('LIMIT | ' + '; '.join(details))
                self.last_limit_log = now
            return
        self.change_state('TRACKING')
        self.send(goal)
