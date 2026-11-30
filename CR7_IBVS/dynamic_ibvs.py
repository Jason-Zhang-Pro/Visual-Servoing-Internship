"""Run this file to track a QR target continuously while dragging it."""
from app.runtime import use_project_python

if __name__=='__main__':
    use_project_python()

import argparse
from app.dynamic_controller import run

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,help='Optional bounded test duration in simulation seconds')
    args=parser.parse_args()
    try:run(args.duration)
    except Exception as exc:
        print(f'Dynamic tracking stopped: {exc}')
        raise SystemExit(1)
