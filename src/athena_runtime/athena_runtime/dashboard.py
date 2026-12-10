"""Local Tk operator station. All values come from ROS subscriptions."""
import base64
import json
import tkinter as tk
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Image
from std_msgs.msg import String
from athena_interfaces.srv import Command


def main():
    rclpy.init()
    node = Node('athena_dashboard')
    root = tk.Tk()
    root.title('ATHENA  |  Laboratory operations')
    client = node.create_client(Command,'/athena/command')
    bridge = CvBridge()
    status = tk.StringVar(value='Waiting for supervisor')
    feedback = tk.StringVar()
    tk.Label(root,textvariable=status,justify='left',anchor='w').pack(fill='x')
    camera = tk.Label(root,text='Waiting for RGB image')
    camera.pack()
    joints = tk.Text(root,height=8,width=66)
    joints.pack()
    def refresh_state(m):
        d = json.loads(m.data)
        status.set(f"{d['posture'].upper()}   {d['fault'] or d['detail']}\n"
                   f"{d['task']}   {d['stage']}   {d['progress']:.0%}\n"
                   f"Destination {d['destination']}   Carrier engaged {d['held']}\n"
                   f"Roll {d['roll']:.3f}   Pitch {d['pitch']:.3f} rad   Feet {d['support']}\n"
                   f"Support margin {1000*d['margin']:.0f} mm   Steps {d['steps']}   "
                   f"Lift verified {d['lift_verified']}")
    last_joint = [0.]
    def refresh_joints(m):
        t = node.get_clock().now().nanoseconds/1e9
        if t-last_joint[0]<.35:
            return
        last_joint[0] = t
        joints.delete('1.0','end')
        joints.insert('end','\n'.join(f'{n:27} {p:+.3f} rad' for n,p in zip(m.name,m.position)))
    def refresh_image(m):
        rgb = bridge.imgmsg_to_cv2(m,'bgr8')
        ok,buf = cv2.imencode('.png',cv2.resize(rgb,(320,240)))
        if ok:
            camera.image = tk.PhotoImage(data=base64.b64encode(buf.tobytes()))
            camera.configure(image=camera.image)
    node.create_subscription(String,'/athena/status',refresh_state,2)
    node.create_subscription(JointState,'/joint_states',refresh_joints,qos_profile_sensor_data)
    node.create_subscription(Image,'/vision/image',refresh_image,qos_profile_sensor_data)
    def send(q):
        if not client.service_is_ready():
            feedback.set('Command service unavailable')
            return
        f = client.call_async(Command.Request(text=q))
        f.add_done_callback(lambda r:feedback.set(r.result().detail))
    controls = tk.Frame(root)
    controls.pack()
    for i,q in enumerate(('stand','walk','stop','estop','reset','arm left ready','arm right ready',
                          'hand left open','hand right release','grasp right','patrol','deliver','home')):
        tk.Button(controls,text=q,command=lambda q=q:send(q)).grid(row=i//5,column=i%5,sticky='ew')
    entry = tk.Entry(root)
    entry.pack(fill='x')
    entry.bind('<Return>',lambda e:send(entry.get()))
    tk.Label(root,textvariable=feedback).pack()
    def pump():
        for _ in range(8):
            rclpy.spin_once(node,timeout_sec=0)
        root.after(25,pump)
    root.after(0,pump)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
