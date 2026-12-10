"""Mass-weighted forward kinematics using the same inertials as Gazebo."""
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
from .common import resource


def rotation(axis, theta):
    x,y,z = axis
    k = np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
    return np.eye(3) + math.sin(theta)*k + (1-math.cos(theta))*(k@k)


def convex_hull(points):
    points = sorted(set((float(x), float(y)) for x,y in points))
    def half(sequence):
        hull = []
        for p in sequence:
            while len(hull) >= 2:
                a,b = hull[-2:]
                if (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]) > 1e-12:
                    break
                hull.pop()
            hull.append(p)
        return hull
    return half(points)[:-1] + half(reversed(points))[:-1]


def edge_clearance(point, hull):
    """Signed distance to the nearest supporting edge of a CCW footprint."""
    if len(hull) < 3:
        return -1.
    x,y = point
    return min(((b[0]-a[0])*(y-a[1])-(b[1]-a[1])*(x-a[0])) /
               math.dist(a,b) for a,b in zip(hull,hull[1:]+hull[:1]))


@dataclass
class Support:
    margin: float
    sole_margins: list
    clearances: list
    polygon: list
    ankle_midpoint: np.ndarray


class BodyMass:
    def __init__(self):
        root = ET.parse(resource('athena_description','urdf/body.xacro')).getroot()
        self.soles = {}
        for side in ('left','right'):
            name = side+'_ankle_roll_link'
            collision = root.find(f"link[@name='{name}']/collision")
            origin = np.fromstring(collision.find('origin').get('xyz'),sep=' ')
            rx,ry,rz = np.fromstring(collision.find('geometry/box').get('size'),sep=' ')/2
            self.soles[name] = origin + np.array([[x,y,-rz] for x in (-rx,rx) for y in (-ry,ry)])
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

    def transforms(self, positions):
        transforms = {'pelvis': (np.eye(3),np.zeros(3))}
        for name,parent,child,xyz,R,axis in self.joints:
            p,t = transforms[parent]
            rot = p@R
            if axis is not None:
                rot = rot@rotation(axis,positions[name])
            transforms[child] = rot, t+p@xyz
        return transforms

    def center(self, positions, payload=None):
        transforms = self.transforms(positions)
        weighted = np.zeros(3)
        mass = 0.
        for name,(m,c) in self.inertia.items():
            r,t = transforms[name]
            weighted += m*(t+r@c)
            mass += m
        if payload is not None:
            load,offset = payload
            r,t = transforms['right_wrist_pitch_link']
            weighted += load*(t+r@offset)
            mass += load
        return weighted/mass, transforms

    def support(self, center, transforms, contacts, roll, pitch):
        level = rotation((0,1,0),pitch) @ rotation((1,0,0),roll)
        projected = (level@center)[:2]
        feet, ankles = [], []
        for name, corners in self.soles.items():
            r,t = transforms[name]
            feet.append((corners @ r.T+t) @ level.T)
            ankles.append(level@t)
        heights = [float(min(foot[:,2])) for foot in feet]
        floor = min(heights)
        footprint = convex_hull(p[:2] for foot,on in zip(feet,contacts) if on for p in foot)
        polygon = [level.T @ (x,y,floor) for x,y in footprint]
        return Support(edge_clearance(projected, footprint),
                       [edge_clearance(projected,convex_hull(foot[:,:2])) for foot in feet],
                       [z-floor for z in heights], polygon, (ankles[0]+ankles[1])/2)
