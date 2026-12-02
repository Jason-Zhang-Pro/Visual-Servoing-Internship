"""连接正在运行的机械臂场景，执行固定目标或持续视觉跟踪。"""
import argparse
from .cli import ChineseArgumentParser
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess

import cv2
import rclpy
from rclpy.signals import SignalHandlerOptions

from .model import NAMES, ROOT, SETTINGS, TARGET
from .servo import Servo, STATE_LABELS
from .world import IMAGE, INFO, JOINTS, build

BRIDGES = [
    f'{IMAGE}@sensor_msgs/msg/Image[ignition.msgs.Image',
    f'{INFO}@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
    f'{JOINTS}@sensor_msgs/msg/JointState[ignition.msgs.Model',
    *(f'/cr7/{name}/position@std_msgs/msg/Float64]ignition.msgs.Double' for name in NAMES),
]


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def run(args):
    with ExitStack() as stack:
        command = ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *BRIDGES]
        bridge = subprocess.Popen(command, start_new_session=True)
        stack.callback(stop, bridge)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.shutdown)
        stream = stack.enter_context((args.output / 'tracking.csv').open('w', newline=''))
        node = Servo(args, stream)
        stack.callback(node.destroy_node)
        try:
            while not node.finished:
                code = bridge.poll()
                if code is not None:
                    raise RuntimeError(f'通信桥接已退出，状态码 {code}')
                rclpy.spin_once(node, timeout_sec=.1)
        except KeyboardInterrupt:
            pass
        finally:
            if node.q is not None:
                node.send(node.q)
            report = dict(mode=args.mode, controller=args.controller, frames=node.frames, tracked_frames=node.tracked,
                          reached_hold=node.converged, final_state=node.state,
                          initial_rms_px=node.initial_rms, final_rms_px=node.final_rms)
            (args.output / 'summary.json').write_text(json.dumps(report, indent=2) + '\n')
            print(f"已停止｜{STATE_LABELS.get(node.state, node.state)}｜帧数={node.frames}｜均方根误差={node.final_rms}", flush=True)
        return 0 if (node.converged if args.mode == 'fixed' else node.tracked > 0) else 1


def main():
    parser = ChineseArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['fixed', 'dynamic', 'build'], help='固定目标、持续跟踪或生成场景')
    parser.add_argument('--controller', choices=['pd', 'lqr'], default='pd', help='选择比例—微分或线性二次控制器')
    parser.add_argument('--attach', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--duration', type=float, help='经过指定实际秒数后停止')
    parser.add_argument('--depth', type=float, default=SETTINGS['controller']['desired_depth_m'], help='目标距离，单位为米')
    parser.add_argument('--output', type=Path, default=Path('logs/gazebo'), help='数据输出目录')
    args = parser.parse_args()
    if not .25 <= args.depth <= .8:
        parser.error('目标距离必须介于 0.25 米和 0.8 米之间')
    if args.duration is not None and args.duration <= 0:
        parser.error('持续时间必须大于零')
    for command in (('ign',) if args.mode == 'build' else ('ign', 'ros2')):
        if not shutil.which(command):
            parser.error(f'找不到 {command}，请先执行 source /opt/ros/humble/setup.bash')
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.mode == 'build':
        print(build(args.output))
        return 0
    os.environ.setdefault("ROS_LOG_DIR", str(args.output / "ros"))
    qr = cv2.imread(str(ROOT / 'assets/qr_target.png'))
    if cv2.QRCodeDetector().detectAndDecode(qr)[0] != TARGET['payload']:
        parser.error('当前图像库无法解码二维码，请按运行说明安装支持二维码解码的版本。')
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
