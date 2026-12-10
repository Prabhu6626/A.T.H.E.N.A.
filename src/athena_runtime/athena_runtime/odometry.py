"""Pelvis odometry from a simulated reference or encoder/IMU/sole measurements."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, JointState
from tf2_ros import TransformBroadcaster

from .balance import BodyMass, rotation
from .common import attitude, floor_contact, read_config, seconds


class PlantedFeet:
    """Estimate pelvis translation by keeping supporting sole centres stationary."""
    def __init__(self, start_xy):
        self.start_xy = start_xy
        self.anchors = {}
        self.position = None

    def update(self, offsets, contacts):
        # offsets are encoder-derived sole centres already rotated into world axes.
        supporting = {i for i,on in enumerate(contacts) if on}
        common = supporting.intersection(self.anchors)
        if common:
            position = np.mean([self.anchors[i]-offsets[i] for i in common],axis=0)
        elif len(supporting)==2:
            xy = self.start_xy if self.position is None else self.position[:2]
            position = np.array([*xy,-(offsets[0][2]+offsets[1][2])/2])
        else:
            self.anchors.clear()
            return None
        self.anchors = {i:self.anchors[i] if i in common else position+offsets[i]
                        for i in supporting}
        self.position = position
        return position


class PelvisOdometry(Node):
    def __init__(self):
        super().__init__('pelvis_odometry')
        source = self.declare_parameter('source','gazebo').value
        self.output = self.create_publisher(Odometry,'/odom',8)
        self.broadcaster = TransformBroadcaster(self)
        if source=='gazebo':
            self.create_subscription(Odometry,'/sim/reference/pelvis',self.reference,SENSOR)
        elif source=='feet':
            self.body = BodyMass()
            self.start_xy = read_config('athena_simulation','lab.json')['stations']['home'][:2]
            self.estimator = PlantedFeet(self.start_xy)
            self.floor_stamps = [-math.inf,-math.inf]
            self.last_stamp = self.previous = None
            self.centre_points = {n:np.mean(c,axis=0) for n,c in self.body.soles.items()}
            for i,side in enumerate(('left','right')):
                self.create_subscription(Contacts,'/contacts/'+side+'_sole',
                    lambda msg,index=i:self.contact(index,msg),SENSOR)
            self.inputs = [Subscriber(self,JointState,'/joint_states',qos_profile=SENSOR),
                           Subscriber(self,Imu,'/imu',qos_profile=SENSOR)]
            self.sync = ApproximateTimeSynchronizer(self.inputs,12,.022)
            self.sync.registerCallback(self.estimate)
        else:
            raise ValueError('odometry source must be gazebo or feet')

    def contact(self,index,msg):
        if floor_contact(msg):
            self.floor_stamps[index] = seconds(msg.header.stamp)

    def publish(self,msg):
        # This node is the sole ROS authority for the moving root transform.
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'pelvis'
        self.output.publish(msg)
        tf = TransformStamped(header=msg.header,child_frame_id=msg.child_frame_id)
        p = msg.pose.pose.position
        tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = p.x,p.y,p.z
        tf.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(tf)

    def reference(self,msg):
        if msg.header.frame_id=='sim_world' and msg.child_frame_id=='pelvis':
            self.publish(msg)

    def estimate(self,joints,imu):
        stamp = seconds(joints.header.stamp)
        if self.last_stamp is not None and stamp < self.last_stamp-.10:
            self.estimator = PlantedFeet(self.start_xy)
            self.last_stamp = self.previous = None
            self.floor_stamps = [-math.inf,-math.inf]
        if self.last_stamp is not None and stamp-self.last_stamp < .019:
            return
        q = imu.orientation
        if not .999 < math.hypot(q.x,q.y,q.z,q.w) < 1.001:
            return
        positions = dict(zip(joints.name,joints.position))
        if any(axis is not None and not math.isfinite(positions.get(name,math.nan))
               for name,_,_,_,_,axis in self.body.joints):
            return
        time_before,self.last_stamp = self.last_stamp,stamp
        roll,pitch,yaw = attitude(q)
        world = rotation((0,0,1),yaw) @ rotation((0,1,0),pitch) @ rotation((1,0,0),roll)
        transforms = self.body.transforms(positions)
        offsets = []
        for link,centre in self.centre_points.items():
            r,t = transforms[link]
            offsets.append(world@(t+r@centre))
        supported = [-.025 <= stamp-s <= .060 for s in self.floor_stamps]
        if time_before is not None and stamp-time_before>.20:
            self.estimator.anchors.clear()
            self.previous = None
        position = self.estimator.update(offsets,supported)
        if position is None:
            self.previous = None
            return
        msg = Odometry()
        msg.header.stamp = joints.header.stamp
        p = msg.pose.pose.position
        p.x,p.y,p.z = map(float,position)
        msg.pose.pose.orientation = q
        if self.previous is not None:
            linear = world.T @ ((position-self.previous)/(stamp-time_before))
            v = msg.twist.twist.linear
            v.x,v.y,v.z = map(float,linear)
        msg.twist.twist.angular = imu.angular_velocity
        self.previous = position
        self.publish(msg)


def main():
    rclpy.init()
    node = PelvisOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
