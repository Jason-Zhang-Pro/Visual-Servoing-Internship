"""从可移植机器人模型及二维码资源生成仿真场景。"""
from pathlib import Path
import subprocess
import warnings
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .model import GAZEBO_ROTATION, HOME, MOUNT, NAMES, OPTICAL_IN_TIP, ROOT, SETTINGS, TARGET, TIP, URDF, Robot

WORLD_NAME = 'cr7_ibvs'
IMAGE = '/cr7/camera/image'
INFO = IMAGE + '/camera_info'
JOINTS = '/cr7/joint_states'


def put(parent, tag, value, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    node.text = str(value)
    return node


def numbers(values):
    return ' '.join(f'{value:.12g}' for value in values)


def plugin(parent, library, name, **config):
    node = ET.SubElement(parent, 'plugin',
                         filename=f'ignition-gazebo-{library}-system',
                         name=f'ignition::gazebo::systems::{name}')
    for key, value in config.items():
        put(node, key, value)
    return node


def mesh_path(mesh):
    return (URDF.parent / mesh.get('filename')).resolve()


def rpy(rotation):
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', message='Gimbal lock detected.*')
        return rotation.as_euler('xyz')


def robot_model(directory):
    robot = ET.parse(URDF).getroot()
    robot.remove(robot.find("./link[@name='world']"))
    robot.remove(robot.find("./joint[@name='fixed']"))
    for mesh in robot.findall('.//mesh'):
        path = mesh_path(mesh)
        if not path.is_file():
            raise FileNotFoundError(path)
        # 该版本的网格管理器可以直接读取绝对路径。
        mesh.set('filename', str(path))
    # 原始模型标注惯量无效，因此使用正值、可实现的各向同性近似惯量。
    # 该设置仅用于当前关闭重力的位置控制仿真。
    for link in robot.findall('link'):
        inertial = link.find('inertial/inertia')
        if inertial is not None:
            diagonal = [float(inertial.get(key)) for key in ('ixx', 'iyy', 'izz')]
            moment = sorted(diagonal)[1]
            inertial.attrib.update(ixx=str(moment), iyy=str(moment), izz=str(moment),
                                   ixy='0', ixz='0', iyz='0')
    path = directory / 'cr7.urdf'
    ET.ElementTree(robot).write(path)
    model = ET.fromstring(subprocess.check_output(['ign', 'sdf', '-p', str(path)])).find('model')
    if model is None or {joint.get('name') for joint in model.findall('joint')} != set(NAMES):
        raise RuntimeError('模型转换未能保留全部六个转动关节')
    model.set('name', 'cr7')
    for link in model.findall('link'):
        put(link, 'gravity', 'false')
    anchor = ET.SubElement(model, 'joint', name='base_to_world', type='fixed')
    put(anchor, 'parent', 'world')
    put(anchor, 'child', 'xMateCR7_base')
    for name, initial in zip(NAMES, HOME):
        plugin(model, 'joint-position-controller', 'JointPositionController',
               joint_name=name, topic=f'/cr7/{name}/position',
               initial_position=initial, use_velocity_commands='true',
               p_gain=8, cmd_min=-1.2, cmd_max=1.2)
    plugin(model, 'joint-state-publisher', 'JointStatePublisher', topic=JOINTS)
    tip = model.find(f"./link[@name='{TIP}']")
    housing = MOUNT['housing_pose_tip']
    transform = Rotation.from_quat(housing[3:])
    # 相机标称包络尺寸：宽 99 毫米、高 23 毫米、厚 20 毫米。
    # 使用简化外壳，并保留已有的近似光学安装位姿。
    optical_axis = GAZEBO_ROTATION.apply([1., 0., 0.])
    housing_up = transform.apply([0., 0., 1.])
    housing_up -= housing_up.dot(optical_axis) * optical_axis
    if np.linalg.norm(housing_up) < 1e-8:
        housing_up = GAZEBO_ROTATION.apply([0., 0., 1.])
    housing_up /= np.linalg.norm(housing_up)
    housing_rotation = Rotation.from_matrix(np.column_stack((
        np.cross(housing_up, optical_axis), housing_up, optical_axis,
    )))
    # 将前表面放在光学原点处，机身位于其后方。
    center = np.asarray(OPTICAL_IN_TIP[:3]) - optical_axis * .010
    visual = ET.SubElement(tip, 'visual', name='d415_housing')
    put(visual, 'pose', numbers([*center, *rpy(housing_rotation)]))
    put(visual, 'visibility_flags', 2)
    put(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size', '.099 .023 .020')
    material = ET.SubElement(visual, 'material')
    put(material, 'ambient', '.25 .25 .27 1')
    put(material, 'diffuse', '.35 .35 .37 1')
    sensor = ET.SubElement(tip, 'sensor', name='d415_rgb', type='camera')
    put(sensor, 'pose', numbers([*OPTICAL_IN_TIP[:3], *rpy(GAZEBO_ROTATION)]))
    put(sensor, 'topic', IMAGE)
    put(sensor, 'always_on', 'true')
    settings = SETTINGS['camera']
    put(sensor, 'update_rate', settings['fps'])
    camera = ET.SubElement(sensor, 'camera')
    put(camera, 'camera_info_topic', INFO)
    put(camera, 'visibility_mask', 1)
    put(camera, 'horizontal_fov', np.deg2rad(settings['fov_deg']))
    image = ET.SubElement(camera, 'image')
    put(image, 'width', settings['resolution'][0])
    put(image, 'height', settings['resolution'][1])
    put(image, 'format', 'R8G8B8')
    clip = ET.SubElement(camera, 'clip')
    put(clip, 'near', 0.03)
    put(clip, 'far', 5)
    return model


def box(link, name, size, pose, gray):
    visual = ET.SubElement(link, 'visual', name=name)
    put(visual, 'pose', numbers(pose))
    put(visual, 'cast_shadows', 'false')
    put(ET.SubElement(ET.SubElement(visual, 'geometry'), 'box'), 'size', numbers(size))
    material = ET.SubElement(visual, 'material')
    for key in ('ambient', 'diffuse', 'emissive'):
        put(material, key, numbers([gray, gray, gray, 1]))


def qr_board():
    model = ET.Element('model', name='QR_Target')
    put(model, 'static', 'true')
    center, rotation, _ = Robot().camera(HOME)
    # 未指定目标位姿时，使用具有可观测位置、尺度和角度偏差的默认位置。
    position = center + rotation @ [0.04, -0.035, 0.48]
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0]) + 0.14
    pose = SETTINGS.get('target', {}).get('world_pose', [*position, 0, 0, yaw])
    if len(pose) != 6 or not np.all(np.isfinite(pose)):
        raise ValueError('目标位姿必须包含六个有限的位置与姿态值')
    put(model, 'pose', numbers(pose))
    link = ET.SubElement(model, 'link', name='card')
    size = TARGET['card_size_m']
    box(link, 'white_card', [size, size, .003], [0, 0, -.0015, 0, 0, 0], 1)
    img = cv2.imread(str(ROOT / 'assets/qr_target.png'), cv2.IMREAD_GRAYSCALE)
    count = TARGET['symbol_modules'] + 2*TARGET['quiet_zone_modules']
    height, width = img.shape
    sample_x = ((np.arange(count) + .5)*width/count).astype(int)
    sample_y = ((np.arange(count) + .5)*height/count).astype(int)
    black = img[np.ix_(sample_y, sample_x)] < 128
    unit = size/count
    for row, pixels in enumerate(black):
        edges = np.flatnonzero(np.diff(np.r_[False, pixels, False]))
        for start, end in edges.reshape(-1, 2):
            x = ((start+end)/2 - count/2)*unit
            y = (count/2 - row - .5)*unit
            box(link, f'qr_{row}_{start}', [(end-start)*unit, unit, .0002],
                [x, y, .0002, 0, 0, 0], 0)
    return model


def build(directory):
    sdf = ET.Element('sdf', version='1.8')
    world = ET.SubElement(sdf, 'world', name=WORLD_NAME)
    plugin(world, 'physics', 'Physics')
    plugin(world, 'scene-broadcaster', 'SceneBroadcaster')
    plugin(world, 'user-commands', 'UserCommands')
    plugin(world, 'sensors', 'Sensors', render_engine='ogre2')
    physics = ET.SubElement(world, 'physics', name='default', type='ignored')
    put(physics, 'max_step_size', '.002')
    put(physics, 'real_time_factor', '1')
    scene = ET.SubElement(world, 'scene')
    put(scene, 'ambient', '.75 .75 .75 1')
    put(scene, 'background', '.35 .36 .40 1')
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    put(light, 'direction', '-.4 .2 -1')
    put(light, 'diffuse', '.85 .85 .85 1')
    world.append(robot_model(directory))
    world.append(qr_board())
    path = directory / 'cr7_ibvs.sdf'
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)
    return path
