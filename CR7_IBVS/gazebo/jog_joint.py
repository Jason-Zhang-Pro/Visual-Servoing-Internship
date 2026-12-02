"""向正在运行的仿真场景发送单关节位置指令。"""
import argparse
from .cli import ChineseArgumentParser
import math
import subprocess

from .model import NAMES, Robot
from .world import WORLD_NAME


def main():
    parser = ChineseArgumentParser(description=__doc__)
    parser.add_argument('joint', type=int, choices=range(1, len(NAMES) + 1))
    parser.add_argument('angle_deg', type=float, help='关节绝对角度，单位为度')
    args = parser.parse_args()
    angle = math.radians(args.angle_deg)
    robot = Robot()
    index = args.joint - 1
    if not robot.lower[index] <= angle <= robot.upper[index]:
        parser.error('目标角度超出模型关节限位')
    topic = f'/cr7/{NAMES[index]}/position'
    try:
        result = subprocess.run(['ign', 'service', '-l'],
                                capture_output=True, text=True, check=True, timeout=5)
        if f'/world/{WORLD_NAME}/control' not in result.stdout.splitlines():
            parser.exit(1, '未找到机械臂场景，请先打开仿真。\n')
        subprocess.run(['ign', 'topic', '-t', topic, '-m', 'ignition.msgs.Double',
                        '-p', f'data: {angle:.12g}'], check=True, timeout=5)
    except (OSError, subprocess.SubprocessError) as exc:
        parser.exit(1, f'无法发送仿真指令： {exc}\n')
    print(f'已发送关节指令：{topic}，角度 {args.angle_deg:g} 度')


if __name__ == '__main__':
    main()
