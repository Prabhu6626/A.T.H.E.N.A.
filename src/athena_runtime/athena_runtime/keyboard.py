"""POSIX keyboard teleoperation with a ROS-time velocity watchdog."""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from athena_interfaces.srv import Command
from .common import clip, read_config


def main():
    rclpy.init()
    node = Node('athena_keyboard')
    client = node.create_client(Command,'/athena/command')
    pub = node.create_publisher(Twist,'/athena/cmd_vel',1)
    joints = {}
    node.create_subscription(JointState,'/joint_states',
        lambda m:joints.update(zip(m.name,m.position)),qos_profile_sensor_data)
    inv = read_config('athena_description','joints.json')
    side,index,speed = 'right',0,.038
    def send(q):
        if client.service_is_ready():
            future = client.call_async(Command.Request(text=q))
            future.add_done_callback(lambda f:print(f.result().detail,flush=True))
    def walk(v,w):
        msg = Twist()
        msg.linear.x,msg.angular.z = float(v),float(w)
        pub.publish(msg)
    keys = {' ':'estop','x':'stop','t':'stand','u':'reset','z':'shutdown','h':'home',
            'o':'hand left open','p':'hand left fist','k':'hand right release','l':'hand right fist',
            'g':'grasp right','b':'arm both home'}
    if not sys.stdin.isatty():
        raise SystemExit('Keyboard requires an interactive terminal')
    print('W/S walk, A/D or Q/E turn, Space latch, X stop, Ctrl-C exit. See COMMAND_REFERENCE.md.')
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        import os
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.02)
            if not select.select([fd],[],[],.03)[0]:
                continue
            ch = os.read(fd,1).decode(errors='ignore').lower()
            if ch=='\x1b':
                seq = ''
                while len(seq)<4 and select.select([fd],[],[],.015)[0]:
                    seq += os.read(fd,1).decode(errors='ignore')
                    if seq[-1:] in ('A','B','C','D','~'):
                        break
                if 'neck_pitch' in joints and 'neck_yaw' in joints:
                    a,b = joints['neck_yaw'],joints['neck_pitch']
                    a += .15*((seq=='[D')-(seq=='[C'))
                    b += .12*((seq in ('[B','[6~'))-(seq in ('[A','[5~')))
                    send(f'head {clip(a,-1.35,1.35)} {clip(b,-.63,1.29)}')
            elif ch in keys:
                send(keys[ch])
            elif ch in 'wsadqe' and ch:
                walk({'w':speed,'s':-speed}.get(ch,0),.085*((ch in 'aq')-(ch in 'de')))
            elif ch in ('+','-'):
                speed = clip(speed+(.005 if ch=='+' else -.005),.008,.045)
                print(f'Speed {speed:.3f} m/s')
            elif ch in ('1','2'):
                side = 'left' if ch=='1' else 'right'
                print('Selected '+side)
            elif ch in ('[',']'):
                index = (index+(1 if ch==']' else -1))%6
                print(list(inv[side+'_arm'])[index])
            elif ch in (',','.'):
                n = list(inv[side+'_arm'])[index]
                if n in joints:
                    lo,hi,*_ = inv[side+'_arm'][n]
                    send(f'joint {n} {clip(joints[n]+(.10 if ch=="." else -.10),lo,hi)}')
            elif ch=='r':
                send('arm '+side+' ready')
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd,termios.TCSADRAIN,old)
        walk(0,0)
        node.destroy_node()
        rclpy.try_shutdown()
