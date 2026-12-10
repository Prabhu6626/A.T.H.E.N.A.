"""Quasi-static footstep targets expressed in the planted foot's heading frame."""
import math

from .common import clip


def smooth(t):
    t = clip(t, 0., 1.)
    return t*t*(3.-2.*t)


def leg(x, y, h, yaw, roll_error, pitch_error):
    # Two 400 mm links with parallel sagittal axes, level sole at touchdown.
    reach = math.sqrt(x*x+y*y+h*h)
    knee = 2*math.acos(clip(reach/.8, 0., 1.))
    hip = -math.atan2(x, math.hypot(h, y)) - knee/2
    roll = math.atan2(y, h)
    return [yaw, roll, hip, knee, -hip-knee+pitch_error, -roll+roll_error]


def rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return c*x-s*y, s*x+c*y


def stride_pose(distance, turn):
    """Centreline separation of successive supports for a constant body twist."""
    if abs(turn) < 1e-7:
        return distance, distance*turn/2, turn
    return distance*math.sin(turn)/turn, distance*2*math.sin(turn/2)**2/turn, turn


def inverse_pose(pose):
    x, y, yaw = pose
    return (*rotate(-x, -y, -yaw), -yaw)


class Gait:
    period = 1.56
    hip_offset = .103

    def __init__(self):
        self.swing = 1
        self.phase = 0.
        self.active = False
        self.start = self.goal = (0., 0., 0.)
        self.last_shift = 0.
        self.wait = 0.
        self.transfer_wait = 0.
        self.settling = False
        self.unloaded = False
        self.completed_steps = 0

    def update(self, dt, v, w, contacts, roll, pitch, sole_margins, clearances):
        moving = abs(v)+abs(w) > .001
        if not self.active and moving and all(contacts):
            self.active = True
            self.goal = stride_pose(v*self.period, w*self.period)
        if self.active:
            support = 1 if self.swing == 1 else 0
            swing_index = 1-support
            previous = self.phase
            self.phase += dt/self.period
            if previous <= .27 <= self.phase and sole_margins[support] < .004:
                self.phase = .27
                self.transfer_wait += dt
                if self.transfer_wait > 1.0:
                    raise ValueError('mass transfer outside stance sole')
            else:
                self.transfer_wait = 0.
            if self.phase >= .26 and not contacts[support]:
                raise ValueError('stance foot lost')
            if .27 < self.phase < .80 and not contacts[swing_index] and clearances[swing_index] >= .008:
                self.unloaded = True
            if self.phase >= .80 and not self.unloaded:
                raise ValueError('swing sole did not unload and clear the floor')
            if self.phase >= .80 and not all(contacts):
                self.phase = .80
                self.wait += dt
                if self.wait > .45:
                    raise ValueError('touchdown timeout')
            else:
                self.wait = 0.
        t = self.phase
        s = smooth((t-.27)/.53)
        shift = self.last_shift + (-self.swing*.088-self.last_shift)*smooth(t/.27)
        if not self.active:
            shift = 0.
        if self.settling:
            shift *= 1-smooth((t-.80)/.20)
        x, y, yaw = (a+(b-a)*s for a,b in zip(self.start,self.goal))
        # One support stays fixed. Its successor lands one commanded stride
        # ahead. The pelvis lies between the two centreline poses.
        body_yaw = yaw/2
        sx, sy = rotate(0., shift, body_yaw)
        body_x, body_y = x/2+sx, y/2+sy
        lift = .035*math.sin(math.pi*s)**2
        joints = []
        for side in (1, -1):
            swing = side == self.swing
            fx, fy, foot_yaw = (x, y, yaw) if swing else (0., 0., 0.)
            ax, ay = rotate(0., side*self.hip_offset, foot_yaw)
            hx, hy = rotate(0., side*self.hip_offset, body_yaw)
            dx, dy = rotate(fx+ax-body_x-hx, fy+ay-body_y-hy, -foot_yaw)
            joints.extend(leg(dx, dy, .778-(lift if swing else 0),
                              foot_yaw-body_yaw, clip(.30*roll, -.075,.075),
                              clip(.30*pitch,-.075,.075)))
        if self.active and t >= 1:
            self.phase = 0.
            self.swing *= -1
            self.start = inverse_pose(self.goal)
            self.last_shift = shift
            self.completed_steps += 1
            self.unloaded = False
            if self.settling:
                self.active = self.settling = False
            else:
                self.settling = not moving
                self.goal = stride_pose(v*self.period, w*self.period) if moving else (0.,0.,0.)
        return joints
