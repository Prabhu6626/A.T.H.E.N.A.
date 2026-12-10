"""Mass-weighted forward kinematics using the same inertials as Gazebo."""
import math
import xml.etree.ElementTree as ET

import numpy as np
from .common import resource


def rotation(axis, theta):
    x,y,z = axis
    k = np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    return np.eye(3) + math.sin(theta)*k + (1-math.cos(theta))*(k@k)


class BodyMass:
    def __init__(self):
        root = ET.parse(resource('athena_description','urdf/body.xacro')).getroot()
        self.inertia = {}
        for link in root.findall('link'):
            inertial = link.find('inertial')
            if inertial is not None:
                self.inertia[link.get('name')] = (float(inertial.find('mass').get('value')),
                    np.fromstring(inertial.find('origin').get('xyz'),sep=' '))
        self.joints = []
        for j in root.findall('joint'):
            o = j.find('origin')
            r,p,y = np.fromstring(o.get('rpy'),sep=' ')
            R = rotation((0,0,1),y)@rotation((0,1,0),p)@rotation((1,0,0),r)
            axis = j.find('axis')
            self.joints.append((j.get('name'),j.find('parent').get('link'),j.find('child').get('link'),
                                np.fromstring(o.get('xyz'),sep=' '),R,
                                None if axis is None else np.fromstring(axis.get('xyz'),sep=' ')))

    def center(self, positions):
        transforms = {'pelvis': (np.eye(3),np.zeros(3))}
        for name,parent,child,xyz,R,axis in self.joints:
            p,t = transforms[parent]
            rot = p@R
            if axis is not None:
                rot = rot@rotation(axis,positions[name])
            transforms[child] = rot, t+p@xyz
        weighted = np.zeros(3)
        mass = 0.
        for name,(m,c) in self.inertia.items():
            r,t = transforms[name]
            weighted += m*(t+r@c)
            mass += m
        return weighted/mass, transforms
