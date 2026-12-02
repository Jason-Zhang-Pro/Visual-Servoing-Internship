"""在世界坐标系中，相对配置基准移动二维码。"""
import argparse
from .cli import ChineseArgumentParser
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from .world import WORLD_NAME, qr_board


def main():
    parser = ChineseArgumentParser(description=__doc__)
    parser.add_argument('dx', type=float, help='相对基准的世界坐标 X 偏移，单位为米')
    parser.add_argument('dy', type=float, help='相对基准的世界坐标 Y 偏移，单位为米')
    parser.add_argument('dz', type=float, help='相对基准的世界坐标 Z 偏移，单位为米')
    parser.add_argument('--yaw', type=float, default=0., help='相对基准的额外偏航角，单位为度')
    args = parser.parse_args()
    x, y, z, _, _, yaw = map(float, qr_board().findtext('pose').split())
    if not np.isfinite([args.dx, args.dy, args.dz, args.yaw]).all():
        parser.error('偏移量必须是有限数值')
    qz, qw = Rotation.from_euler('z', yaw + np.deg2rad(args.yaw)).as_quat()[2:]
    result = subprocess.run([
        'ign', 'service', '-s', f'/world/{WORLD_NAME}/set_pose',
        '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
        '--timeout', '3000',
        '--req', f'name: "QR_Target" position: {{x: {x+args.dx} y: {y+args.dy} z: {z+args.dz}}} '
                 f'orientation: {{z: {qz} w: {qw}}}',
    ], check=True, capture_output=True, text=True)
    if 'data: true' not in result.stdout:
        parser.exit(1, result.stdout + result.stderr)
    print(result.stdout.strip())


if __name__ == '__main__':
    main()
