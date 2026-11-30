"""Continuous moving-target IBVS, separate from the fixed-target experiment."""
import csv
from datetime import datetime,timezone,timedelta
import json
import math
import msvcrt
import time

import cv2
import numpy as np
from .connection import connect
from .config import ROOT,LOGS,SETTINGS
from .controller import (CENTER,FOCAL,TargetNotVisible,annotate,downward_velocity,
                         ensure_camera,image_features,interaction_and_jacobian,
                         live_status,matrix,qr_angle,set_q,square)
from .viewer_launcher import ensure_visualization
from .z_monitor import summarize_z


def run(duration=None):
    """Run until viewer Stop, Ctrl+C, simulator Stop, or optional test duration."""
    LOGS.mkdir(exist_ok=True)
    lock=(LOGS/'dynamic_controller.lock').open('a+b')
    lock.seek(0,2)
    if not lock.tell():lock.write(b'0');lock.flush()
    lock.seek(0)
    try:msvcrt.locking(lock.fileno(),msvcrt.LK_NBLCK,1)
    except OSError:raise RuntimeError('A dynamic controller is already running')
    folder=LOGS/'dynamic_runs'/datetime.now(timezone(timedelta(hours=8))).strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    stop_file=LOGS/'dynamic_stop.request'
    stop_file.unlink(missing_ok=True)
    ensure_visualization()
    client,sim,base,joints=connect()
    if sim.getSimulationState()!=sim.simulation_stopped:
        raise RuntimeError('Stop the other simulation/controller before dynamic tracking')
    target=sim.getObject('/QR_Target');tip=sim.getObject('/xMateCR7_link6_respondable')
    camera=ensure_camera(sim,tip,target)
    if math.degrees(math.acos(np.clip(-matrix(sim,camera)[2,2],-1,1)))>5:
        raise RuntimeError('Use downward home before starting dynamic tracking')
    for h in joints:
        mode=sim.getJointMode(h)
        if isinstance(mode,(list,tuple)):mode=mode[0]
        if mode!=sim.jointmode_kinematic:raise RuntimeError('Kinematic joints required')
    limits=np.array([sim.getJointInterval(h)[1] for h in joints])
    lower=limits[:,0]+.01;upper=limits.sum(axis=1)-.01
    depth_goal=SETTINGS['controller']['desired_depth_m']
    width=sim.getObjectFloatParam(target,sim.objfloatparam_objbbox_max_x)-sim.getObjectFloatParam(target,sim.objfloatparam_objbbox_min_x)
    info=json.loads((ROOT/'assets/qr_target_info.json').read_text(encoding='utf-8'))
    a=width*info['symbol_modules']/(info['symbol_modules']+2*info['quiet_zone_modules'])
    desired=square(CENTER,FOCAL*a/depth_goal)
    detector=cv2.QRCodeDetector()
    old_props={h:sim.getModelProperty(h) for h in [base,target]}
    permissions=sim.getObjectInt32Param(target,sim.objintparam_manipulation_permissions)
    dt=sim.getSimulationTimeStep()
    rows=[];events=[];started=False;hold=False;last_state=None
    began=time.monotonic();last_wall=began;sequence=0
    report={'mode':'dynamic continuous IBVS','camera_object':'D455_RGB','camera_profile':SETTINGS['camera'],'depth_source':'simulator center depth',
            'target_motion_feedforward':False,'blind_reacquisition':False,
            'desired_depth_m':depth_goal,'output':str(folder)}

    def state(name,**details):
        nonlocal last_state
        live_status(name,desired_depth_m=depth_goal,mode='dynamic',**details)
        if name!=last_state:
            events.append({'time_s':sim.getSimulationTime(),'state':name,**details})
            print(f'DYNAMIC: {name} {details}',flush=True);last_state=name

    try:
        for h,p in old_props.items():sim.setModelProperty(h,p|sim.modelproperty_not_reset)
        sim.setObjectInt32Param(target,sim.objintparam_manipulation_permissions,permissions|15)
        sim.setStepping(True);sim.startSimulation();started=True
        state('TRACKING')
        while True:
            if stop_file.exists():report['stop_reason']='viewer stop button';break
            if duration is not None and sim.getSimulationTime()>=duration:
                report['stop_reason']='test duration';break
            if sim.getSimulationState()==sim.simulation_stopped:
                report['stop_reason']='simulator stop';break
            q=np.array([sim.getJointPosition(h) for h in joints])
            cam=matrix(sim,camera);end=matrix(sim,tip)
            down=math.degrees(math.acos(np.clip(-cam[2,2],-1,1)))
            velocity=np.zeros(6);center_error=rms=yaw=float('nan');detected=False
            center_offset=np.array([float('nan'),float('nan')])
            depth=float((cam[:,:3].T@(np.asarray(sim.getObjectPosition(target,sim.handle_world))-cam[:,3]))[2])
            try:
                frame,points=image_features(sim,camera,detector)
                detected=True
                center_offset=points.mean(axis=0)-CENTER
                center_error=float(np.linalg.norm(center_offset))
                rms=float(np.sqrt(np.mean((points-desired)**2)));yaw=qr_angle(points)
                if hold:
                    hold=rms<2.5 and center_error<3 and abs(math.degrees(yaw))<.8 and down<.2
                else:
                    hold=rms<1.5 and center_error<2 and abs(math.degrees(yaw))<.5 and down<.2
                if hold:
                    state('HOLD',center_error_px=center_error,angle_deg=math.degrees(yaw))
                else:
                    waypoint=desired
                    if abs(math.degrees(yaw))>8:
                        waypoint=square(CENTER,FOCAL*a/depth_goal,yaw-np.clip(yaw,-.18,.18))
                    H,depth=interaction_and_jacobian(sim,camera,target,joints,points)
                    velocity=downward_velocity(sim,camera,joints,H,(points-waypoint).reshape(-1)/FOCAL,
                                                SETTINGS['controller']['gain'],SETTINGS['controller']['damping'])
                    peak=np.max(np.abs(velocity));cap=SETTINGS['controller']['max_joint_speed_rad_s']
                    if peak>cap:velocity*=cap/peak
                    if np.any(q+velocity*dt<lower) or np.any(q+velocity*dt>upper):
                        velocity[:]=0;state('LIMIT',error='Joint limit: motion held, observation continues')
                    else:
                        state('TRACKING',center_error_px=center_error,angle_deg=math.degrees(yaw))
                if sequence%5==0:
                    cv2.imencode('.png',annotate(frame,points,desired))[1].tofile(str(folder/'live.png'))
            except TargetNotVisible:
                hold=False
                state('LOST',error='QR lost: holding robot; move QR back into view')
            rows.append([sequence,sim.getSimulationTime(),rms,depth,*q,*velocity,float('nan'),center_error,*center_offset,
                         math.degrees(yaw),float(cam[2,3]),float(end[2,3]),down,int(detected),last_state])
            if np.any(velocity):set_q(sim,joints,q+velocity*dt)
            sim.step();sequence+=1
            # Wall-time pacing makes manual dragging and Stop usable.
            delay=last_wall+dt-time.monotonic()
            if delay>0:time.sleep(delay)
            last_wall=time.monotonic()
    except KeyboardInterrupt:
        report['stop_reason']='keyboard interrupt'
    except BaseException as exc:
        report['error']=str(exc);state('ERROR',error=str(exc));raise
    finally:
        if started:
            before=np.array([sim.getJointPosition(h) for h in joints])
            if sim.getSimulationState()!=sim.simulation_stopped:
                sim.stopSimulation()
                deadline=time.monotonic()+10
                while sim.getSimulationState()!=sim.simulation_stopped:
                    if time.monotonic()>deadline:raise RuntimeError('Simulation stop timeout')
                    time.sleep(.03)
            sim.setStepping(False)
            after=np.array([sim.getJointPosition(h) for h in joints])
            report['stop_joint_jump_rad']=float(np.max(np.abs(after-before)))
        for h,p in old_props.items():sim.setModelProperty(h,p)
        sim.setObjectInt32Param(target,sim.objintparam_manipulation_permissions,permissions|15)
        if rows:
            with (folder/'trajectory.csv').open('w',newline='',encoding='utf-8') as f:
                w=csv.writer(f);w.writerow(['step','time_s','rms_px','depth_m',*[f'q{i}_rad' for i in range(1,7)],
                  *[f'qdot{i}_rad_s' for i in range(1,7)],'smallest_singular_value','center_error_px',
                  'center_dx_px','center_dy_px','qr_angle_deg','camera_world_z_m','end_world_z_m',
                  'camera_down_error_deg','detected','state']);w.writerows(rows)
            summarize_z(folder)
            report.update(samples=len(rows),lost_frames=sum(not r[-2] for r in rows),
                          max_camera_down_error_deg=max(r[23] for r in rows))
        (folder/'events.json').write_text(json.dumps(events,indent=2),encoding='utf-8')
        (folder/'result.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        state('STOPPED',error=report.get('error',''),message=report.get('stop_reason','stopped'))
        print('Dynamic tracking stopped. Logs:',folder,flush=True)

