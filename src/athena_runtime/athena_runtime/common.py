"""Shared units, inventory and ROS message constructors."""
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def resource(package, relative):
    return Path(get_package_share_directory(package)) / relative


def read_config(package, name):
    return json.loads(resource(package, 'config/' + name).read_text())


def clip(value, low, high):
    return max(low, min(high, value))


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def floor_contact(msg):
    floor = 'epoxy_floor::body::slab_col'
    return any((c.positions or c.depths) and
               (c.collision1.name.endswith(floor) or c.collision2.name.endswith(floor))
               for c in msg.contacts)


def trajectory(names, positions, duration):
    nanos = round(duration * 1e9)
    point = JointTrajectoryPoint(positions=[float(v) for v in positions],
                                 time_from_start=Duration(sec=nanos // 10**9,
                                                          nanosec=nanos % 10**9))
    return JointTrajectory(joint_names=list(names), points=[point])


def attitude(q):
    return (math.atan2(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x + q.y*q.y)),
            math.asin(clip(2*(q.w*q.y - q.z*q.x), -1, 1)),
            math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.z*q.z + q.y*q.y)))


def fingers(style):
    curls = {'open': [0]*5, 'release': [0]*5, 'fist': [1]*5,
             'power': [.78, .82, .88, .94, 1], 'pinch': [.87, .80, .08, .08, .09],
             'precision': [.80, .66, .7, .16, .18]}
    return [a*b for a in curls[style] for b in (.87, 1.24, .96)]
