"""Restore the CoppeliaSim observer view without changing robot pose."""
import math
from .connection import connect
import numpy as np


def restore(sim,base):
    camera=sim.getObject('/DefaultCamera')
    target=sim.getObject('/QR_Target',{'noError':True})
    shapes=sim.getObjectsInTree(base,sim.sceneobject_shape,0)
    if target!=-1:shapes.append(target)
    position=np.array([1.6,-1.9,1.6])
    look_at=np.array([-.15,-.10,.55])
    z=look_at-position;z/=np.linalg.norm(z)
    x=np.cross([0.,0.,1.],z);x/=np.linalg.norm(x)
    y=np.cross(z,x)
    sim.setObjectMatrix(camera,sim.handle_world,np.column_stack((x,y,z,position)).reshape(-1).tolist())
    sim.adjustView(0,camera,0)
    result=sim.cameraFitToView(0,shapes,1,.8)
    assert result==1,'Could not fit main view'
    sim.setObjectSel([])
    print('Observer view restored. Robot and target poses unchanged.')


