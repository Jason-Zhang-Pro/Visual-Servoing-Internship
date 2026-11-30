"""CoppeliaSim transport; no ROS or real robot connection."""
from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import zmq
from .config import SETTINGS


def connect_sim():
    cfg=SETTINGS['connection']
    client=RemoteAPIClient(host=cfg['host'],port=cfg['port'])
    client.socket.setsockopt(zmq.RCVTIMEO,cfg['timeout_ms'])
    client.socket.setsockopt(zmq.SNDTIMEO,cfg['timeout_ms'])
    sim=client.require('sim')
    return client,sim


def connect():
    client,sim=connect_sim()
    base=sim.getObject('/xMateCR7')
    handles=sim.getObjectsInTree(base,sim.sceneobject_joint,0)
    by_name={sim.getObjectAlias(h):h for h in handles}
    if len(handles)!=6:raise RuntimeError('Expected six CR7 joints')
    return client,sim,base,[by_name[f'joint{i}'] for i in range(1,7)]
