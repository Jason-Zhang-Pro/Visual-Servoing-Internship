"""Fixed-target, eye-in-hand IBVS using four QR corners and a kinematic CR7."""
from __future__ import annotations
import csv
import json
import math
import shutil
import time

from .connection import connect
from .qr_detection import detect_corners,decode_payload
from .config import ROOT, LOGS, SETTINGS, STAGING
import numpy as np
import cv2

OUT=LOGS/'ibvs'
WIDTH,HEIGHT=SETTINGS['camera']['resolution']
BOUNDS=np.array([WIDTH,HEIGHT])
FOV=math.radians(SETTINGS['camera']['fov_deg'])
FOCAL=WIDTH/(2*math.tan(FOV/2))
CENTER=(BOUNDS-1)/2


class TargetNotVisible(RuntimeError):
    pass


def live_status(state,**values):
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'live_status.json').write_text(json.dumps({'state':state,'updated_at':time.time(),**values}),encoding='utf-8')


def write_image(name,image):
    cv2.imencode('.png',image)[1].tofile(str(OUT/name))


def matrix(sim,h):
    return np.asarray(sim.getObjectMatrix(h,sim.handle_world)).reshape(3,4)


def set_q(sim,joints,q):
    for h,v in zip(joints,q):
        sim.setJointPosition(h,float(v))


def square(center,side,angle=0.):
    points=np.array([[-.5,-.5],[.5,-.5],[.5,.5],[-.5,.5]])*side
    c,s=math.cos(angle),math.sin(angle)
    return points@np.array([[c,s],[-s,c]])+np.asarray(center)


def qr_angle(points):
    # Detector ordering follows QR finder-pattern orientation, not screen position.
    edge=points[1]-points[0]
    return math.atan2(edge[1],edge[0])


def image_features(sim,camera,detector):
    sim.handleVisionSensor(camera)
    buf,res=sim.getVisionSensorImg(camera)
    rgb=np.frombuffer(buf,dtype=np.uint8).reshape(res[1],res[0],3)
    bgr=cv2.cvtColor(np.flipud(rgb).copy(),cv2.COLOR_RGB2BGR)
    found,points=detect_corners(detector,bgr)
    if not found or points is None:
        write_image('detection_failed.png',bgr)
        raise TargetNotVisible('QR is not fully visible. Reacquire the target before IBVS.')
    corners=points.reshape(4,2).astype(float)
    if np.any(corners<8) or np.any(corners>BOUNDS-9):
        raise TargetNotVisible('QR is too close to the image boundary.')
    return bgr,corners


def annotate(image,points,desired=None):
    image=image.copy()
    c=tuple(np.rint(CENTER).astype(int))
    cv2.drawMarker(image,c,(255,170,0),cv2.MARKER_CROSS,28,2)
    if desired is not None:
        cv2.polylines(image,[np.rint(desired).astype(np.int32)],True,(50,210,50),2)
    cv2.polylines(image,[np.rint(points).astype(np.int32)],True,(40,80,240),2)
    for i,p in enumerate(points):
        cv2.putText(image,str(i),tuple(np.rint(p).astype(int)),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,180,255),2)
    return image


def interaction_and_jacobian(sim,camera,target,joints,corners):
    cam=matrix(sim,camera)
    # Coppelia sensor axes: x left, y up, z forward. OpenCV: x right, y down.
    optical_rotation=cam[:,:3]@np.diag([-1.,-1.,1.])
    pc=cam[:,3]
    pt=np.asarray(sim.getObjectPosition(target,sim.handle_world))
    depth=float((cam[:,:3].T@(pt-pc))[2])
    if depth<0.15:
        raise RuntimeError('Target depth too small or target behind camera')
    normalized=(corners-CENTER)/FOCAL
    L=[]
    for x,y in normalized:
        L.extend([[-1/depth,0,x/depth,x*y,-(1+x*x),y],
                  [0,-1/depth,y/depth,1+y*y,-x*y,-x]])
    J=camera_jacobian(sim,camera,joints)
    return np.asarray(L)@J,depth


def camera_jacobian(sim,camera,joints):
    cam=matrix(sim,camera)
    optical_rotation=cam[:,:3]@np.diag([-1.,-1.,1.])
    pc=cam[:,3]
    J=np.zeros((6,6))
    for i,h in enumerate(joints):
        jm=matrix(sim,h)
        axis=jm[:,2]
        J[:3,i]=optical_rotation.T@np.cross(axis,pc-jm[:,3])
        J[3:,i]=optical_rotation.T@axis
    return J


def downward_velocity(sim,camera,joints,H,error,gain,damping):
    """Damped image task with two equality constraints keeping optical Z down."""
    cam=matrix(sim,camera)
    rotation=cam[:,:3]@np.diag([-1.,-1.,1.])
    down_local=rotation.T@np.array([0.,0.,-1.])
    desired_omega=3.*np.cross([0.,0.,1.],down_local)[:2]
    A=camera_jacobian(sim,camera,joints)[3:5]
    system=np.block([[H.T@H+damping*damping*np.eye(6),A.T],[A,np.zeros((2,2))]])
    rhs=np.r_[-gain*H.T@error,desired_omega]
    return np.linalg.solve(system,rhs)[:6]


def reacquire(sim,camera,target,joints,detector,q,qmin,qmax):
    """Simulation-only acquisition using target position; NOT image feedback."""
    print('QR outside view: simulator-position reacquisition, then image-only IBVS.',flush=True)
    for k in range(80):
        cam=matrix(sim,camera)
        rotation=cam[:,:3]@np.diag([-1.,-1.,1.])
        local=rotation.T@(np.asarray(sim.getObjectPosition(target,sim.handle_world))-cam[:,3])
        if local[2]<.15:
            raise RuntimeError('Target is behind or too close to the camera. Load a valid starting scene.')
        # Aim the view toward the known target center; allow translation and tilt.
        # Holding a full 6D pose here can unnecessarily drive a wrist into a limit.
        feature=local[:2]/local[2]
        virtual_pixel=(feature*FOCAL+CENTER).reshape(1,2)
        H,_=interaction_and_jacobian(sim,camera,target,joints,virtual_pixel)
        delta=downward_velocity(sim,camera,joints,H,feature,.15,.004)
        peak=np.max(np.abs(delta))
        if peak>.015:delta*=.015/peak
        next_q=q+delta
        if np.any(next_q<qmin) or np.any(next_q>qmax):
            raise RuntimeError('Reacquisition would reach a joint limit; move the target back into view.')
        set_q(sim,joints,next_q);q=next_q
        time.sleep(.05)
        try:
            image,points=image_features(sim,camera,detector)
            if np.min(points)>45 and np.all(points<BOUNDS-46):
                print(f'QR reacquired after {k+1} small moves.',flush=True)
                return q,image,points
        except TargetNotVisible:
            continue
    raise RuntimeError('Unable to reacquire QR within bounded motion. Move it closer to the camera view.')


def ensure_camera(sim,tip,target):
    from .camera import configure_camera
    return configure_camera(sim,tip)


def run(max_steps=None,desired_depth=None):
    max_steps=SETTINGS['controller']['max_steps'] if max_steps is None else max_steps
    desired_depth=SETTINGS['controller']['desired_depth_m'] if desired_depth is None else desired_depth
    OUT.mkdir(parents=True,exist_ok=True)
    scene_output=LOGS/'scenes'
    scene_output.mkdir(parents=True,exist_ok=True)
    from .viewer_launcher import ensure_visualization
    ensure_visualization()
    live_status('STARTING',desired_depth_m=desired_depth)
    client,sim,base,joints=connect()
    if sim.getSimulationState()!=sim.simulation_stopped:
        raise RuntimeError('Stop simulation before starting IBVS')
    for h in joints:
        mode=sim.getJointMode(h)
        if isinstance(mode,(list,tuple)):mode=mode[0]
        if mode!=sim.jointmode_kinematic:
            raise RuntimeError('IBVS baseline requires kinematic joints')
    target=sim.getObject('/QR_Target')
    target_pose=np.asarray(sim.getObjectPose(target,sim.handle_world))
    target_permissions=sim.getObjectInt32Param(target,sim.objintparam_manipulation_permissions)
    original_q=np.array([sim.getJointPosition(h) for h in joints])
    limits=np.array([sim.getJointInterval(h)[1] for h in joints])
    qmin,qmax=limits[:,0]+.01,limits.sum(axis=1)-.01
    detector=cv2.QRCodeDetector()
    staging=STAGING
    staging.mkdir(exist_ok=True)
    sim.saveScene(str(staging/'xMateCR7_before_IBVS.ttt').replace('\\','/'))
    started=False
    original_model_property=sim.getModelProperty(base)
    preserve_model_state=False
    rows=[]
    current_q=original_q.copy()
    report={'converged':False,'camera_object':'D455_RGB','camera_profile':SETTINGS['camera']}
    acquired_q=original_q.copy()
    reacquired=False
    try:
        tip=sim.getObject('/xMateCR7_link6_respondable')
        camera=ensure_camera(sim,tip,target)
        if float(matrix(sim,camera)[:,2]@matrix(sim,tip)[:,2])<.999999:
            raise RuntimeError('Saved D455 camera axis differs from flange axis. Check the saved camera mounting; no automatic motion performed.')
        down_angle=math.degrees(math.acos(np.clip(-matrix(sim,camera)[2,2],-1,1)))
        if down_angle>5:
            from .home import home_down
            home_down(sim,joints,target)
            original_q=np.array([sim.getJointPosition(h) for h in joints])
            acquired_q=original_q.copy()
            current_q=original_q.copy()
        relative_mount=sim.getObjectPose(camera,tip)
        axis_alignment=float(matrix(sim,camera)[:,2]@matrix(sim,tip)[:,2])
        if abs(axis_alignment-1)>1e-7:
            raise RuntimeError('Camera Z axis is not aligned with the end-link Z axis')
        try:
            taught_image,taught=image_features(sim,camera,detector)
        except TargetNotVisible:
            acquired_q,taught_image,taught=reacquire(sim,camera,target,joints,detector,original_q.copy(),qmin,qmax)
            reacquired=True
        payload=decode_payload(detector,taught_image)
        if payload!='ROKAE_CR7_TARGET_001':
            raise RuntimeError('Cannot verify QR payload/orientation in initial image')
        if not .25<=desired_depth<=.8:
            raise ValueError('Desired depth must be 0.25..0.8 m')
        # Explicit QR TL/TR/BR/BL targets: centered, upright, fronto-parallel.
        width=sim.getObjectFloatParam(target,sim.objfloatparam_objbbox_max_x)-sim.getObjectFloatParam(target,sim.objfloatparam_objbbox_min_x)
        info=json.loads((ROOT/'assets/qr_target_info.json').read_text(encoding='utf-8-sig'))
        symbol_width=width*info['symbol_modules']/(info['symbol_modules']+2*info['quiet_zone_modules'])
        desired=square(CENTER,FOCAL*symbol_width/desired_depth)
        if np.any(desired<30) or np.any(desired>BOUNDS-31):
            raise RuntimeError('Desired QR size does not fit inside the image')
        write_image('taught.png',annotate(taught_image,taught))
        warp=cv2.getPerspectiveTransform(taught.astype(np.float32),desired.astype(np.float32))
        desired_image=cv2.warpPerspective(taught_image,warp,(WIDTH,HEIGHT),borderValue=(235,235,235))
        write_image('desired.png',annotate(desired_image,desired))
        q=acquired_q.copy()
        current_q=q.copy()
        initial_image,initial=image_features(sim,camera,detector)
        write_image('initial.png',annotate(initial_image,initial,desired))
        initial_rms=float(np.sqrt(np.mean((initial-desired)**2)))
        print(f'QR detected. Initial RMS image error: {initial_rms:.3f} px',flush=True)
        # Verify image-axis and joint-Jacobian conventions against real rendered features.
        H,depth=interaction_and_jacobian(sim,camera,target,joints,initial)
        col=int(np.argmax(np.linalg.norm(H,axis=0)))
        perturbed=q.copy();perturbed[col]+=.015
        try:
            set_q(sim,joints,perturbed)
            _,test=image_features(sim,camera,detector)
        finally:
            set_q(sim,joints,q)
        observed=(test-initial).reshape(-1)/FOCAL
        predicted=H[:,col]*.015
        cosine=float(observed@predicted/(np.linalg.norm(observed)*np.linalg.norm(predicted)))
        print(f'Image Jacobian direction check: cosine={cosine:.4f}',flush=True)
        if cosine<.8:
            raise RuntimeError('Image-axis/Jacobian validation failed; control not started')
        sim.saveScene(str(staging/'xMateCR7_IBVS_start.ttt').replace('\\','/'))
        shutil.copy2(staging/'xMateCR7_IBVS_start.ttt',scene_output/'ibvs_start.ttt')
        dt=sim.getSimulationTimeStep()
        sim.setObjectInt32Param(target,sim.objintparam_manipulation_permissions,0)
        # Avoid stop -> initial-pose reset -> sequential final-pose rewrite.
        sim.setModelProperty(base,original_model_property|sim.modelproperty_not_reset)
        preserve_model_state=True
        sim.setStepping(True)
        sim.startSimulation()
        started=True
        consecutive=0
        for k in range(max_steps):
            if np.max(np.abs(np.asarray(sim.getObjectPose(target,sim.handle_world))-target_pose))>1e-7:
                raise RuntimeError('Target moved: this experiment requires a fixed target')
            frame,points=image_features(sim,camera,detector)
            pixel_error=(points-desired).reshape(-1)
            rms=float(np.sqrt(np.mean(pixel_error**2)))
            center_offset=points.mean(axis=0)-CENTER
            center_error=float(np.linalg.norm(center_offset))
            angle=qr_angle(points)
            angle_deg=math.degrees(angle)
            # Large QR rotations can collapse a direct four-corner IBVS path.
            # Turn incrementally at the current center/scale, then center/approach.
            turning=abs(angle_deg)>8
            if turning:
                side=float(np.mean(np.linalg.norm(np.roll(points,-1,axis=0)-points,axis=1)))
                waypoint=square(points.mean(axis=0),side,angle-np.clip(angle,-.18,.18))
            else:
                waypoint=desired
            error=(points-waypoint).reshape(-1)/FOCAL
            H,depth=interaction_and_jacobian(sim,camera,target,joints,points)
            singular=np.linalg.svd(H,compute_uv=False)
            down_angle=math.degrees(math.acos(np.clip(-matrix(sim,camera)[2,2],-1,1)))
            camera_world_z=float(matrix(sim,camera)[2,3])
            end_world_z=float(matrix(sim,tip)[2,3])
            # Damped least squares: qdot=-lambda*(L*J)^+*image_error.
            damping=SETTINGS['controller']['damping']
            velocity=downward_velocity(sim,camera,joints,H,error,SETTINGS['controller']['gain'],damping)
            peak=np.max(np.abs(velocity))
            if peak>SETTINGS['controller']['max_joint_speed_rad_s']:velocity*=SETTINGS['controller']['max_joint_speed_rad_s']/peak
            rows.append([k,k*dt,rms,depth,*q,*velocity,float(singular[-1]),center_error,*center_offset,angle_deg,camera_world_z,end_world_z,down_angle])
            if k%10==0:
                live_status('RUNNING',desired_depth_m=desired_depth,center_error_px=center_error,angle_deg=angle_deg,rms_px=rms)
                print(f'step={k:03d} t={k*dt:.2f}s RMS={rms:.3f}px center={center_error:.3f}px angle={angle_deg:.2f}deg depth={depth:.3f}m camera_Z={camera_world_z:.4f}m',flush=True)
                write_image('live.png',annotate(frame,points,desired))
            consecutive=consecutive+1 if rms<1.5 and center_error<2.0 and abs(angle_deg)<.5 and down_angle<.2 else 0
            if consecutive>=5:
                report['converged']=True
                break
            qnext=q+velocity*dt
            if np.any(qnext<qmin) or np.any(qnext>qmax):
                index=int(np.flatnonzero((qnext<qmin)|(qnext>qmax))[0])
                raise RuntimeError(f'Joint {index+1} limit approached ({math.degrees(q[index]):.2f} deg); motion stopped')
            set_q(sim,joints,qnext)
            q=qnext;current_q=q.copy()
            sim.step()
        final_image,final=image_features(sim,camera,detector)
        write_image('final.png',annotate(final_image,final,desired))
        final_rms=float(np.sqrt(np.mean((final-desired)**2)))
        final_center=final.mean(axis=0)
        report.update({'initial_rms_px':initial_rms,'final_rms_px':final_rms,
                       'image_center_px':CENTER.tolist(),
                       'initial_qr_center_px':initial.mean(axis=0).tolist(),
                       'final_qr_center_px':final_center.tolist(),
                       'final_center_error_px':float(np.linalg.norm(final_center-CENTER)),
                       'desired_depth_m':desired_depth,'final_depth_m':depth,
                       'desired_feature_source':'Canonical upright square: QR top-left/top-right/bottom-right/bottom-left',
                       'initial_angle_deg':math.degrees(qr_angle(initial)),
                       'final_angle_deg':math.degrees(qr_angle(final)),
                       'final_decoded_payload':decode_payload(detector,final_image),
                       'steps':len(rows),'simulation_seconds':rows[-1][1],
                       'initial_q_rad':acquired_q.tolist(),'final_q_rad':q.tolist(),
                       'reacquisition_used':reacquired,
                       'reacquisition_source':'simulator target pose, outside IBVS feedback loop' if reacquired else None,
                       'desired_corners_px':desired.tolist(),'final_corners_px':final.tolist(),
                       'target_pose_world':target_pose.tolist(),'camera_resolution':[WIDTH,HEIGHT],
                       'focal_px':FOCAL,'image_jacobian_direction_cosine':cosine,
                       'camera_pose_relative_to_end_link':relative_mount,
                       'camera_end_link_z_axis_dot_product':axis_alignment,
                       'depth_source':'simulator target-center depth (ideal depth baseline)',
                       'jacobian_source':'geometric joint axes from simulator; no Pinocchio',
                       'feedback_source':'OpenCV detection of rendered QR corners, not joint-angle error',
                       'mode':'kinematic; no gravity, torque control or collision avoidance',
                       'threshold_px':1.5,'required_consecutive_frames':5,'camera_down_error_deg':down_angle,'max_camera_down_error_deg':max(r[-1] for r in rows)})
        if not report['converged']:
            raise RuntimeError(f'Max iterations reached; final RMS={final_rms:.3f}px')
    except BaseException as exc:
        report['error']=str(exc)
        live_status('ERROR',desired_depth_m=desired_depth,error=str(exc))
        raise
    finally:
        if started:
            before_stop=np.array([sim.getJointPosition(h) for h in joints])
            sim.stopSimulation()
            deadline=time.monotonic()+10
            while sim.getSimulationState()!=sim.simulation_stopped:
                if time.monotonic()>deadline:raise RuntimeError('Stop timeout')
                time.sleep(.05)
            sim.setStepping(False)
            after_stop=np.array([sim.getJointPosition(h) for h in joints])
            report['stop_joint_jump_rad']=float(np.max(np.abs(after_stop-before_stop)))
            report['stop_pose_preserved']=report['stop_joint_jump_rad']<1e-7
            print(f"STOP CHECK: maximum joint jump {report['stop_joint_jump_rad']:.9f} rad",flush=True)
        else:
            set_q(sim,joints,original_q)
        if preserve_model_state:
            sim.setModelProperty(base,original_model_property)
        sim.setObjectInt32Param(target,sim.objintparam_manipulation_permissions,target_permissions)
        if rows:
            with (OUT/'trajectory.csv').open('w',newline='',encoding='utf-8') as f:
                w=csv.writer(f);w.writerow(['step','time_s','rms_px','depth_m',*[f'q{i}_rad' for i in range(1,7)],*[f'qdot{i}_rad_s' for i in range(1,7)],'smallest_singular_value','center_error_px','center_dx_px','center_dy_px','qr_angle_deg','camera_world_z_m','end_world_z_m','camera_down_error_deg']);w.writerows(rows)
        report_path=OUT/('result.json' if report.get('converged') else 'last_error.json')
        report_path.write_text(json.dumps(report,indent=2),encoding='utf-8')
        if report.get('converged'):
            live_status('CONVERGED',desired_depth_m=desired_depth,center_error_px=report.get('final_center_error_px'),angle_deg=report.get('final_angle_deg'))
        from .z_monitor import summarize_z, archive_run
        if rows:
            # Save diagnostics on both success and failure, with a unique run folder.
            summarize_z(OUT)
        archive_run(OUT,report,has_samples=bool(rows))
    sim.saveScene(str(staging/'xMateCR7_IBVS_result.ttt').replace('\\','/'))
    shutil.copy2(staging/'xMateCR7_IBVS_result.ttt',scene_output/'ibvs_result.ttt')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    data=np.asarray(rows,dtype=float)
    fig,ax=plt.subplots(figsize=(7,4),layout='constrained')
    ax.plot(data[:,1],data[:,2],color='#2563eb',linewidth=2)
    ax.plot(data[:,1],data[:,17],color='#d97706',linewidth=1.5,label='QR center error')
    ax.axhline(1.5,color='#16a34a',linestyle='--',label='1.5 px threshold')
    ax.set(xlabel='Simulation time (s)',ylabel='RMS image error (pixels)',title='Fixed-target IBVS: rendered QR corner feedback')
    ax.grid(alpha=.2);ax.legend()
    fig.savefig(OUT/'error_curve.png',dpi=160);plt.close(fig)
    comparison=np.hstack((annotate(initial_image,initial,desired),annotate(final_image,final,desired)))
    cv2.putText(comparison,'INITIAL',(30,45),cv2.FONT_HERSHEY_SIMPLEX,1.2,(0,0,220),3)
    cv2.putText(comparison,'FINAL',(WIDTH+30,45),cv2.FONT_HERSHEY_SIMPLEX,1.2,(0,150,0),3)
    write_image('comparison.png',comparison)
    print(f"PASS: image RMS {initial_rms:.3f} -> {final_rms:.3f} px; center error {report['final_center_error_px']:.3f} px; target stayed fixed",flush=True)


