"""Expand the official D455 Xacro, import it, and mount it on the CR7 end link."""
from pathlib import Path
import json
import math
import shutil
import sys
import xml.etree.ElementTree as ET
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
import xacro
from app.config import ROOT,STAGING,SETTINGS
from app.connection import connect


def main():
    model_dir=ROOT/'models/D455'
    original=model_dir/'source/realsense2_description'
    stage=STAGING/'d455'
    stage.mkdir(parents=True,exist_ok=True)
    pkg=stage/'realsense2_description'
    shutil.copytree(original,pkg,dirs_exist_ok=True)
    for file in (pkg/'urdf').glob('*.xacro'):
        text=file.read_text(encoding='utf-8').replace('$(find realsense2_description)',pkg.as_posix())
        file.write_text(text,encoding='utf-8')
    wrapper=stage/'d455_camera.xacro'
    wrapper.write_text(f'''<robot name="realsense_d455" xmlns:xacro="http://ros.org/wiki/xacro">
<xacro:include filename="{(pkg/'urdf/_d455.urdf.xacro').as_posix()}"/>
<link name="d455_mount"/>
<xacro:sensor_d455 parent="d455_mount" name="d455" use_nominal_extrinsics="true" use_mesh="true">
<origin xyz="0 0 0" rpy="0 0 0"/>
</xacro:sensor_d455></robot>''',encoding='utf-8')
    doc=xacro.process_file(str(wrapper))
    xml=doc.toprettyxml(indent='  ')
    portable=xml.replace('package://realsense2_description/meshes/','meshes/')
    (model_dir/'meshes').mkdir(exist_ok=True)
    shutil.copy2(original/'meshes/d455.stl',model_dir/'meshes/d455.stl')
    (model_dir/'d455.urdf').write_text(portable,encoding='utf-8')
    absolute=xml.replace('package://realsense2_description/',pkg.as_posix()+'/')
    urdf=stage/'d455_absolute.urdf';urdf.write_text(absolute,encoding='utf-8')
    parsed=ET.fromstring(portable)
    assert all(j.attrib['type']=='fixed' for j in parsed.findall('joint'))
    client,sim,base,joints=connect()
    if sim.getSimulationState()!=sim.simulation_stopped:raise RuntimeError('Stop the active controller before importing')
    model=sim.getObject('/D455',{'noError':True})
    if model==-1:
        sim.saveScene((STAGING/'before_d455.ttt').as_posix())
        before=set(sim.getObjectsInTree(sim.handle_scene,sim.handle_all,0))
        plugin=client.require('simURDF')
        name=getattr(plugin,'import')(urdf.as_posix(),8+32)
        created=[h for h in sim.getObjectsInTree(sim.handle_scene,sim.handle_all,0) if h not in before]
        roots=[h for h in created if sim.getObjectParent(h)==-1]
        assert len(roots)==1,roots
        model=roots[0];sim.setObjectAlias(model,'D455')
    else:
        name='D455 (resumed existing import)'
        created=sim.getObjectsInTree(model,sim.handle_all,0)
    tip=sim.getObject('/xMateCR7_link6_respondable')
    # ROS body +X looks forward; map it to the flange +Z.
    rotation=np.array([[0.,1.,0.],[0.,0.,1.],[1.,0.,0.]])
    sim.setObjectParent(model,tip,False)
    sim.setObjectMatrix(model,tip,np.column_stack((rotation,[0.,0.,0.])).reshape(-1).tolist())
    shape_names={sim.getObjectAlias(h):h for h in created if sim.getObjectType(h)==sim.sceneobject_shape}
    physical=[h for n,h in shape_names.items() if n=='d455_link_visual']
    assert physical,shape_names
    # Coppelia's STL import axis convention differs from this mesh's source axes.
    # Align the housing to the official 26 x 124 x 29 mm collision box.
    collision=shape_names['d455_link_respondable']
    for h in physical:
        sim.setObjectPosition(h,collision,[0,0,0])
        sim.setObjectOrientation(h,collision,[math.pi/2,0,0])
        sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,1)
    points=[]
    for h in physical:
        parameters=[sim.objfloatparam_objbbox_min_x,sim.objfloatparam_objbbox_max_x,
                    sim.objfloatparam_objbbox_min_y,sim.objfloatparam_objbbox_max_y,
                    sim.objfloatparam_objbbox_min_z,sim.objfloatparam_objbbox_max_z]
        values=[sim.getObjectFloatParam(h,p) for p in parameters]
        vertices=np.array([[x,y,z] for x in values[:2] for y in values[2:4] for z in values[4:6]])
        m=np.array(sim.getObjectMatrix(h,tip)).reshape(3,4)
        points.append(np.asarray(vertices).reshape(-1,3)@m[:,:3].T+m[:,3])
    bounds=np.vstack(points);lo=bounds.min(axis=0);hi=bounds.max(axis=0)
    surface=sim.getObjectFloatParam(tip,sim.objfloatparam_objbbox_max_z)
    shift=np.array([-(lo[0]+hi[0])/2,-(lo[1]+hi[1])/2,surface+.001-lo[2]])
    sim.setObjectPosition(model,tip,shift.tolist())
    for h in shape_names.values():
        sim.setObjectInt32Param(h,sim.shapeintparam_static,1)
        sim.setObjectInt32Param(h,sim.shapeintparam_respondable,0)
        if h not in physical:sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,0)
    # Optical frames are rebuilt from the expanded URDF if the importer merged them.
    frames={'d455_mount':model}
    pending=list(parsed.findall('joint'))
    while pending:
        progressed=False
        for joint in pending[:]:
            parent=joint.find('parent').attrib['link'];child=joint.find('child').attrib['link']
            if parent not in frames:continue
            alias='D455_frame_'+child
            h=sim.getObject('/'+alias,{'noError':True})
            if h==-1:h=sim.createDummy(.003);sim.setObjectAlias(h,alias)
            sim.setObjectParent(h,frames[parent],False)
            origin=joint.find('origin')
            xyz=[float(x) for x in origin.attrib.get('xyz','0 0 0').split()] if origin is not None else [0,0,0]
            rpy=[float(x) for x in origin.attrib.get('rpy','0 0 0').split()] if origin is not None else [0,0,0]
            # URDF uses Rz(yaw) Ry(pitch) Rx(roll), construct the matrix explicitly.
            r,p,y=rpy;cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);cy,sy=math.cos(y),math.sin(y)
            R=np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                        [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
            sim.setObjectMatrix(h,frames[parent],np.column_stack((R,xyz)).reshape(-1).tolist())
            sim.setObjectInt32Param(h,sim.objintparam_visibility_layer,0)
            frames[child]=h;pending.remove(joint);progressed=True
        if not progressed:raise RuntimeError('Cannot reconstruct URDF frame tree')
    optical=frames['d455_color_optical_frame']
    sensor_frame=sim.getObject('/D455_RGB_sensor_frame',{'noError':True})
    if sensor_frame==-1:sensor_frame=sim.createDummy(.003);sim.setObjectAlias(sensor_frame,'D455_RGB_sensor_frame')
    sim.setObjectParent(sensor_frame,optical,False)
    sim.setObjectOrientation(sensor_frame,optical,[0,0,math.pi])
    sim.setObjectInt32Param(sensor_frame,sim.objintparam_visibility_layer,0)
    camera=sim.getObject('/D455_RGB')
    sim.setObjectParent(camera,sensor_frame,False)
    sim.setObjectPose(camera,sensor_frame,[0,0,0,0,0,0,1])
    cm=np.array(sim.getObjectMatrix(camera,tip)).reshape(3,4)
    assert abs(cm[2,2]-1)<1e-7,cm
    assert len(sim.getObjectsInTree(base,sim.sceneobject_joint,0))==6
    sim.handleVisionSensor(camera)
    sim.setObjectSel([model])
    sim.saveModel(model,(stage/'D455.ttm').as_posix())
    sim.saveScene((STAGING/'CR7_D455_scene.ttt').as_posix())
    shutil.copy2(stage/'D455.ttm',model_dir/'D455.ttm')
    shutil.copy2(STAGING/'CR7_D455_scene.ttt',ROOT/'models/CR7_D455_scene.ttt')
    report={'source':'https://github.com/realsenseai/realsense-ros','commit':(model_dir/'source/commit.txt').read_text().strip(),
            'urdf_links':len(parsed.findall('link')),'urdf_fixed_joints':len(parsed.findall('joint')),
            'imported_name':name,'mesh_dimensions_m':(hi-lo).tolist(),'body_gap_m':.001,
            'camera_pose_relative_to_end_link':sim.getObjectPose(camera,tip),
            'optical_z_aligned_with_flange_z':True,'robot_actuated_joints':6,
            'coppelia_stl_axis_correction':'visual housing aligned to official collision box axes',
            'sensor_settings_preserved':SETTINGS['camera'],
            'notes':['Nominal extrinsics only; real device calibration is not reproduced.',
                     'Official D455 inertia is explicitly marked unreliable; shapes are static, non-respondable.',
                     'URDF geometry does not implement stereo matching, RealSense depth noise, or IMU signals.',
                     'Rear surface is positioned flush to flange with 1 mm clearance; no real mounting bracket is modeled.']}
    (model_dir/'import_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
