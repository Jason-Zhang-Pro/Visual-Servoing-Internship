"""Downward-facing inspection home; all-zero joints are intentionally not used."""
import math
import numpy as np
from .config import SETTINGS


def home_down(sim,joints,target):
    if sim.getSimulationState()!=sim.simulation_stopped:
        raise RuntimeError('Stop simulation before homing')
    p=sim.getObjectPosition(target,sim.handle_world)
    q2=SETTINGS['home']['joint2_rad'];q3=SETTINGS['home']['joint3_rad']
    radial=.49*math.sin(q2)+.36*math.sin(q2-q3)
    q1=math.atan2(p[1],p[0])-math.atan2(-.151,radial)
    q1=(q1+math.pi)%(2*math.pi)-math.pi
    q=[q1,q2,q3,0.,q2-q3-math.pi,0.]
    for h,value in zip(joints,q):
        _,interval=sim.getJointInterval(h)
        if not interval[0]+.01<=value<=sum(interval)-.01:
            raise RuntimeError('Downward home outside joint limits')
    for h,value in zip(joints,q):sim.setJointPosition(h,value)
    tip=sim.getObject('/xMateCR7_link6_respondable')
    m=np.array(sim.getObjectMatrix(tip,sim.handle_world)).reshape(3,4)
    angle=math.degrees(math.acos(np.clip(-m[2,2],-1,1)))
    if angle>1e-4:raise RuntimeError(f'Downward home verification failed: {angle} deg')
    print(f'Downward home ready. End Z -> world -Z, angular error {angle:.6f} deg.')
    return q
