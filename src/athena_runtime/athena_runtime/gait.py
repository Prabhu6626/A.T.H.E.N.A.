"""Quasi-static, contact-gated footstep generator. All distances in metres."""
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


class Gait:
    period = 1.56

    def __init__(self):
        self.swing = 1
        self.phase = 0.
        self.active = False
        self.start_x = self.start_yaw = 0.
        self.step = self.turn = 0.
        self.last_shift = 0.
        self.wait = 0.
        self.transfer_wait = 0.
        self.settling = False

    def update(self, dt, v, w, contacts, roll, pitch, sole_margins):
        moving = abs(v)+abs(w) > .001
        if not self.active and moving and all(contacts):
            self.active = True
            self.step, self.turn = v*self.period, w*self.period
        if self.active:
            support = 1 if self.swing == 1 else 0
            previous = self.phase
            self.phase += dt/self.period
            if previous <= .27 <= self.phase and sole_margins[support] < .004:
                self.phase = .27
                self.transfer_wait += dt
                if self.transfer_wait > 1.0:
                    raise ValueError('mass transfer outside stance sole')
            else:
                self.transfer_wait = 0.
            # Confirm the support sole before unloading the other leg.
            if .26 <= self.phase < .76 and not contacts[support]:
                raise ValueError('stance foot lost')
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
        x = self.start_x + (self.step-self.start_x)*s
        yaw = self.start_yaw + (self.turn-self.start_yaw)*s
        lift = .035*math.sin(math.pi*s)**2
        if self.settling:
            shift *= 1-smooth((t-.80)/.20)
        joints = []
        for side in (1, -1):
            swing = side == self.swing
            factor = 1 if swing else -1
            joints.extend(leg(factor*x, -shift, .778-(lift if swing else 0),
                              factor*yaw, clip(.30*roll, -.075,.075),
                              clip(.30*pitch,-.075,.075)))
        if self.active and t >= 1:
            self.phase = 0.
            self.swing *= -1
            self.start_x, self.start_yaw = -x, -yaw
            self.last_shift = shift
            if self.settling:
                self.__init__()
            elif not moving:
                self.step = self.turn = 0.
                self.settling = True
            else:
                self.step, self.turn = v*self.period, w*self.period
        return joints
