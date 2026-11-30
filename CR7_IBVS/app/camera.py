"""Shared D455 setup. Preserve the user mount; never create a flange camera."""
import json
import math
from .config import ROOT,SETTINGS

CAMERA_PATH='/D455_RGB'

def configure_camera(sim,tip):
    model=sim.getObject('/D455',{'noError':True})
    if model==-1:
        raise RuntimeError('Load the saved D455 scene before starting tracking.')
    frame=sim.getObject('/D455_RGB_sensor_frame',{'noError':True})
    if frame==-1:
        saved=json.loads((ROOT/SETTINGS['camera']['mount_file']).read_text(encoding='utf-8'))
        frame=sim.createDummy(.003)
        sim.setObjectAlias(frame,'D455_RGB_sensor_frame')
        sim.setObjectParent(frame,model,False)
        sim.setObjectPose(frame,model,saved['sensor_frame_pose_model'])
    camera=sim.getObject(CAMERA_PATH,{'noError':True})
    width,height=SETTINGS['camera']['resolution']
    angle=math.radians(SETTINGS['camera']['fov_deg'])
    if camera==-1:
        camera=sim.createVisionSensor(1+2+4+64,[width,height,0,0],
                [.015,3.,angle,.025,0,0,.65,.65,.65,0,0])
        sim.setObjectAlias(camera,'D455_RGB')
    sim.setObjectParent(camera,frame,False)
    sim.setObjectPose(camera,frame,[0,0,0,0,0,0,1])
    sim.setObjectInt32Param(camera,sim.visionintparam_resolution_x,width)
    sim.setObjectInt32Param(camera,sim.visionintparam_resolution_y,height)
    sim.setObjectFloatParam(camera,sim.visionfloatparam_perspective_angle,angle)
    sim.setObjectInt32Param(camera,sim.objintparam_visibility_layer,0)
    sim.setObjectInt32Param(frame,sim.objintparam_visibility_layer,0)
    # The current sensor origin is inside the housing: exclude self-occlusion.
    for h in sim.getObjectsInTree(model,sim.sceneobject_shape,0):
        prop=sim.getObjectSpecialProperty(h)
        sim.setObjectSpecialProperty(h,prop&~sim.objectspecialproperty_renderable)
    return camera
