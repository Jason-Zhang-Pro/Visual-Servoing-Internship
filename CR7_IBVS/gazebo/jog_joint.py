"""Send one CR7 joint position command to a running Gazebo Fortress scene."""
import argparse
import math
import subprocess

from .model import NAMES, Robot
from .world import WORLD_NAME


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('joint', type=int, choices=range(1, len(NAMES) + 1))
    parser.add_argument('angle_deg', type=float, help='Absolute joint angle in degrees')
    args = parser.parse_args()
    angle = math.radians(args.angle_deg)
    robot = Robot()
    index = args.joint - 1
    if not robot.lower[index] <= angle <= robot.upper[index]:
        parser.error('Requested angle is outside the URDF joint limits')
    topic = f'/cr7/{NAMES[index]}/position'
    try:
        result = subprocess.run(['ign', 'service', '-l'],
                                capture_output=True, text=True, check=True, timeout=5)
        if f'/world/{WORLD_NAME}/control' not in result.stdout.splitlines():
            parser.exit(1, 'CR7 scene not found. Open it in Gazebo first.\n')
        subprocess.run(['ign', 'topic', '-t', topic, '-m', 'ignition.msgs.Double',
                        '-p', f'data: {angle:.12g}'], check=True, timeout=5)
    except (OSError, subprocess.SubprocessError) as exc:
        parser.exit(1, f'Could not send the Gazebo command: {exc}\n')
    print(f'Sent {topic}: {args.angle_deg:g} deg')


if __name__ == '__main__':
    main()
