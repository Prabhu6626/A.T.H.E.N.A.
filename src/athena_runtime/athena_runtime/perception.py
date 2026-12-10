"""Registered RGB-D marker localisation in the calibrated optical frame."""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from sensor_msgs.msg import CameraInfo, Image


class Detector(Node):
    def __init__(self):
        super().__init__('marker_detector')
        self.bridge = CvBridge()
        self.k = None
        self.create_subscription(CameraInfo,'/vision/camera_info',self.info,SENSOR)
        self.inputs = [Subscriber(self, Image, '/vision/'+t, qos_profile=SENSOR)
                       for t in ('image','depth_image')]
        self.sync = ApproximateTimeSynchronizer(self.inputs, 6, .05)
        self.sync.registerCallback(self.images)
        self.outputs = {n:self.create_publisher(PointStamped,'/athena/'+n,5)
                        for n in ('carrier','guide','worktop')}

    def info(self, msg):
        self.k = msg.k

    def images(self, rgb, depth):
        if self.k is None or self.k[0]<=0 or self.k[4]<=0:
            return
        hsv = cv2.cvtColor(self.bridge.imgmsg_to_cv2(rgb,'bgr8'),cv2.COLOR_BGR2HSV)
        zmap = self.bridge.imgmsg_to_cv2(depth,'passthrough')
        if zmap.shape != hsv.shape[:2] or depth.encoding not in ('16UC1','32FC1'):
            return
        # Fit the wood surface after colour segmentation. Sample in 3-D so
        # foreshortening does not bias the plane residual near the far edge.
        rows,cols = np.where(cv2.inRange(hsv,(5,45,35),(28,155,245))[::8,::8] != 0)
        rows,cols = rows*8,cols*8
        depth_m = zmap[rows,cols].astype(float) * (.001 if depth.encoding=='16UC1' else 1.)
        valid = np.isfinite(depth_m) & (depth_m>.12) & (depth_m<2.)
        zs,us,vs = depth_m[valid],cols[valid],rows[valid]
        if len(zs)>=24:
            cloud = np.column_stack(((us-self.k[2])*zs/self.k[0],(vs-self.k[5])*zs/self.k[4],zs))
            rng = np.random.default_rng(31)
            best = []
            for _ in range(18):
                a,b,c = cloud[rng.choice(len(cloud),3,replace=False)]
                n = np.cross(b-a,c-a)
                if np.linalg.norm(n)<1e-6:
                    continue
                inliers = np.flatnonzero(abs((cloud-a)@n)<.012*np.linalg.norm(n))
                if len(inliers)>len(best):
                    best = inliers
            if len(best)>=max(20,len(cloud)*.53):
                m = PointStamped(header=rgb.header)
                m.header.frame_id = 'camera_optical'
                m.point.x,m.point.y,m.point.z = map(float,np.median(cloud[best],axis=0))
                self.outputs['worktop'].publish(m)
        for name,lo,hi in [('carrier',(4,165,55),(24,255,255)),('guide',(137,90,45),(170,255,255))]:
            mask = cv2.inRange(hsv,np.array(lo),np.array(hi))
            count, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
            if count < 2:
                continue
            i = 1+int(np.argmax(stats[1:,cv2.CC_STAT_AREA]))
            if stats[i,cv2.CC_STAT_AREA]<18:
                continue
            values = zmap[labels==i].astype(float)
            if depth.encoding=='16UC1':
                values *= .001
            valid = values[np.isfinite(values) & (values>.04) & (values<8.)]
            if len(valid)<10:
                continue
            z = float(np.median(valid))
            u,v = centers[i]
            point = PointStamped(header=rgb.header)
            point.header.frame_id = 'camera_optical'
            point.point.x = (u-self.k[2])*z/self.k[0]
            point.point.y = (v-self.k[5])*z/self.k[4]
            point.point.z = z
            self.outputs[name].publish(point)


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
