"""Live CoppeliaSim integration check; explicitly moves the QR target."""
import json
from pathlib import Path
import sys
import threading
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from app.config import LOGS
from app.connection import connect
from app.dynamic_controller import run

result={}


def exercise():
    original=None;sim=None;target=None
    try:
        client,sim,base,joints=connect();target=sim.getObject('/QR_Target')
        original=sim.getObjectPose(target,sim.handle_world)
        def status():
            try:return json.loads((LOGS/'ibvs/live_status.json').read_text(encoding='utf-8'))
            except (OSError,ValueError):return {}
        def wait_for(predicate,timeout=45):
            deadline=time.monotonic()+timeout
            while not predicate():
                if time.monotonic()>deadline:raise RuntimeError('Dynamic validation wait timeout')
                time.sleep(.1)
        wait_for(lambda:status().get('state')=='HOLD')
        moved=original.copy();moved[0]+=.02
        sim.setObjectPose(target,sim.handle_world,moved)
        wait_for(lambda:status().get('state')=='TRACKING')
        peak=status().get('center_error_px')
        wait_for(lambda:status().get('state')=='HOLD')
        result['translation_recovery']={'target_move_m':.02,'initial_error_px':peak,'final_status':status()}
        far=moved.copy();far[0]+=.8
        sim.setObjectPose(target,sim.handle_world,far)
        wait_for(lambda:status().get('state')=='LOST')
        q0=[sim.getJointPosition(h) for h in joints];time.sleep(.5)
        q1=[sim.getJointPosition(h) for h in joints]
        result['lost_target_joint_motion_rad']=max(abs(a-b) for a,b in zip(q0,q1))
        sim.setObjectPose(target,sim.handle_world,moved)
        wait_for(lambda:status().get('state') in ['TRACKING','HOLD'])
        wait_for(lambda:status().get('state')=='HOLD')
        result['reappeared_status']=status()
        sim.setObjectPose(target,sim.handle_world,original)
        wait_for(lambda:status().get('state')=='TRACKING')
        wait_for(lambda:status().get('state')=='HOLD')
        result['passed']=result['lost_target_joint_motion_rad']<1e-8
    except BaseException as exc:
        result.update(passed=False,error=str(exc))
        if original is not None:
            try:sim.setObjectPose(target,sim.handle_world,original)
            except Exception:pass
    finally:
        (LOGS/'dynamic_validation.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
        (LOGS/'dynamic_stop.request').write_text('validation finished',encoding='utf-8')
        print('DYNAMIC VALIDATION:',json.dumps(result,indent=2),flush=True)


if __name__=='__main__':
    worker=threading.Thread(target=exercise,daemon=True);worker.start()
    run(duration=60)
    worker.join(timeout=2)
    if not result.get('passed'):raise SystemExit(1)
