"""Load the CR7 chain and saved camera mount using Orocos KDL."""
from pathlib import Path
import json
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as kdl
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / 'models/CR7/xMateCR7_portable.urdf'
SETTINGS = json.loads((ROOT / 'config/default.json').read_text(encoding='utf-8-sig'))
MOUNT = json.loads((ROOT / SETTINGS['camera']['mount_file']).read_text(encoding='utf-8-sig'))
TARGET = json.loads((ROOT / 'assets/qr_target_info.json').read_text(encoding='utf-8-sig'))
NAMES = tuple(f'joint{i}' for i in range(1, 7))
HOME = np.asarray(MOUNT['home_q_rad'])
TIP = 'xMateCR7_link6'
OPTICAL_IN_TIP = MOUNT['camera_pose_tip']
# Coppelia camera is left/up/forward. ROS optical is right/down/forward.
OPTICAL_ROTATION = Rotation.from_quat(OPTICAL_IN_TIP[3:]) * Rotation.from_euler('z', np.pi + np.pi)
# Gazebo camera is forward/left/up.
GAZEBO_ROTATION = OPTICAL_ROTATION * Rotation.from_matrix([[0, -1, 0], [0, 0, -1], [1, 0, 0]])


def vector(text):
    return kdl.Vector(*map(float, text.split()))


class Robot:
    def __init__(self):
        xml = ET.parse(URDF)
        chain = kdl.Chain()
        limits = []
        for name in NAMES:
            joint = xml.find(f"./joint[@name='{name}']")
            origin = joint.find('origin')
            rotation = kdl.Rotation.RPY(*map(float, origin.get('rpy').split()))
            position = vector(origin.get('xyz'))
            axis = rotation * vector(joint.find('axis').get('xyz'))
            chain.addSegment(kdl.Segment(
                joint.find('child').get('link'),
                kdl.Joint(name, position, axis, kdl.Joint.RotAxis),
                kdl.Frame(rotation, position),
            ))
            limit = joint.find('limit')
            limits.append([float(limit.get(key)) for key in ('lower', 'upper', 'velocity')])
        chain.addSegment(kdl.Segment(
            'camera_optical', kdl.Joint('camera', kdl.Joint.Fixed),
            kdl.Frame(kdl.Rotation.Quaternion(*OPTICAL_ROTATION.as_quat()),
                      kdl.Vector(*OPTICAL_IN_TIP[:3])),
        ))
        self.chain = chain
        self.fk = kdl.ChainFkSolverPos_recursive(chain)
        self.jacobian = kdl.ChainJntToJacSolver(chain)
        self.lower, self.upper, self.speed = np.asarray(limits).T

    def camera(self, positions):
        joints = kdl.JntArray(len(NAMES))
        for i, position in enumerate(positions):
            joints[i] = position
        frame = kdl.Frame()
        jac = kdl.Jacobian(len(NAMES))
        if self.fk.JntToCart(joints, frame) < 0 or self.jacobian.JntToJac(joints, jac) < 0:
            raise RuntimeError('KDL failed to evaluate the camera chain')
        rotation = np.array([[frame.M[i, j] for j in range(3)] for i in range(3)])
        position = np.array([frame.p[i] for i in range(3)])
        jacobian = np.array([[jac[i, j] for j in range(len(NAMES))] for i in range(6)])
        return position, rotation, np.vstack((rotation.T @ jacobian[:3], rotation.T @ jacobian[3:]))
