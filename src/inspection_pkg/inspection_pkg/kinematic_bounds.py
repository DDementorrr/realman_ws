"""URDF-derived necessary reach conditions, to avoid impossible IK calls.

This is an algebraic search optimization, not a collision/safety threshold.
It never certifies reachability and leaves model geometry and limits intact.
"""
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

class ReachBounds:
    def __init__(self, text):
        xml=ET.fromstring(text);joints=[xml.find(f"joint[@name='joint{i}']") for i in range(1,7)]
        for i,j in enumerate(joints):
            parent='base_link' if i==0 else f'Link{i}'
            if j is None or j.get('type')!='revolute' or j.find('parent').get('link')!=parent or j.find('child').get('link')!=f'Link{i+1}':
                raise ValueError('Reach bound requires the actual base_link -> Link6 serial chain')
        xyz=[np.fromstring(j.find('origin').get('xyz','0 0 0'),sep=' ') for j in joints]
        self.center=xyz[0];self.radius=sum(np.linalg.norm(t) for t in xyz[1:])
        self.wrist_radius=sum(np.linalg.norm(t) for t in xyz[1:-1])
        rpy=np.fromstring(joints[-1].find('origin').get('rpy','0 0 0'),sep=' ')
        offset=Rotation.from_euler('xyz',rpy).as_matrix().T@xyz[-1]
        axis=np.fromstring(joints[-1].find('axis').get('xyz'),sep=' ');axis/=np.linalg.norm(axis)
        self.axis=axis;self.axial=float(offset@axis);self.lateral=float(np.linalg.norm(offset-self.axial*axis))

    def excluded(self,T,position_tolerance=.001,angle_tolerance=np.deg2rad(.5)):
        if np.linalg.norm(T[:3,3]-self.center)>self.radius+position_tolerance+1e-9:return True
        wrist=T[:3,3]-T[:3,:3]@self.axis*self.axial
        margin=self.lateral+position_tolerance+2*abs(self.axial)*np.sin(angle_tolerance/2)
        return bool(np.linalg.norm(wrist-self.center)>self.wrist_radius+margin+1e-9)
