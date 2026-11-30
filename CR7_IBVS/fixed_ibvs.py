"""Fixed-target CR7 IBVS; auxiliary commands: view, home, restore-view, read, load-scene."""
from app.runtime import use_project_python

if __name__=='__main__':
    use_project_python()

import argparse
import json
import shutil


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command',choices=['run','view','home','restore-view','read','load-scene'],nargs='?',default='run')
    parser.add_argument('--depth',type=float,default=None)
    parser.add_argument('--max-steps',type=int,default=None)
    args=parser.parse_args()
    if args.command=='run':
        from app.controller import run
        run(args.max_steps,args.depth)
    elif args.command=='view':
        from app.visualization import main as show
        show()
    elif args.command=='load-scene':
        from app.connection import connect_sim
        from app.config import ROOT,STAGING
        client,sim=connect_sim()
        if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Stop simulation before loading')
        STAGING.mkdir(parents=True,exist_ok=True)
        path=STAGING/'ibvs_ready.ttt'
        shutil.copy2(ROOT/'models/ibvs_ready.ttt',path)
        sim.loadScene(str(path).replace('\\','/'))
        sim.handleVisionSensor(sim.getObject('/D455_RGB'))
        print('IBVS scene loaded from an ASCII staging path.')
    else:
        from app.connection import connect
        from app.config import ROOT,STAGING
        client,sim,base,joints=connect()
        if args.command=='read':
            print(json.dumps({'q_rad':[sim.getJointPosition(h) for h in joints]},indent=2))
        elif args.command=='home':
            from app.home import home_down
            home_down(sim,joints,sim.getObject('/QR_Target'))
            sim.handleVisionSensor(sim.getObject('/D455_RGB'))
        elif args.command=='restore-view':
            from app.view import restore
            restore(sim,base)


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:raise SystemExit(130)
    except Exception as exc:
        print(f'Operation stopped: {exc}')
        print('Check logs/ibvs/last_error.json and CoppeliaSim state.')
        raise SystemExit(1)
