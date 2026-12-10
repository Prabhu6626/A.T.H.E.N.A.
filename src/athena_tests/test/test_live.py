"""Opt-in destructive-to-simulation acceptance case. Use a fresh lab instance."""
import json
import math
import os
import time

import pytest
import rclpy
from athena_interfaces.action import Mission
from athena_interfaces.srv import Command
from controller_manager_msgs.srv import ListControllers
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String

pytestmark = pytest.mark.skipif(os.environ.get('ATHENA_LIVE')!='1',reason='requires a fresh running lab')


def test_commissioning_sequence():
    rclpy.init()
    node = rclpy.create_node('athena_acceptance')
    state,pos,odom = {},{},[]
    node.create_subscription(String,'/athena/status',lambda m:state.update(json.loads(m.data)),10)
    node.create_subscription(JointState,'/joint_states',lambda m:pos.update(zip(m.name,m.position)),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',lambda m:odom.append(m.pose.pose.position),qos_profile_sensor_data)
    cmd = node.create_client(Command,'/athena/command')
    manager = node.create_client(ListControllers,'/controller_manager/list_controllers')
    mission = ActionClient(node,Mission,'/athena/mission')
    def wait(pred,timeout=25):
        end = time.monotonic()+timeout
        while not pred():
            assert time.monotonic()<end, state
            rclpy.spin_once(node,timeout_sec=.12)
    def call(q,expected=True):
        result = cmd.call_async(Command.Request(text=q))
        wait(result.done)
        assert result.result().accepted==expected, result.result().detail
    try:
        wait(lambda:state.get('posture')=='standing' and len(pos)==56 and odom,70)
        assert manager.wait_for_service(timeout_sec=5)
        f = manager.call_async(ListControllers.Request())
        wait(f.done)
        active = {c.name for c in f.result().controller if c.state=='active'}
        assert {'joint_state_broadcaster','legs_controller','head_controller','left_arm_controller',
                'right_arm_controller','left_hand_controller','right_hand_controller'}<=active
        for q,j,target in [('head .32 .18','neck_yaw',.32),('arm left ready','left_elbow_pitch',-1.05),
                           ('hand right fist','right_middle_middle',1.24),
                           ('hand right open','right_middle_middle',0.)]:
            call(q)
            wait(lambda:not state.get('task') and abs(pos[j]-target)<.09)
        call('arm both home')
        wait(lambda:abs(pos['left_elbow_pitch']+.10)<.09 and not state['task'])
        start = odom[-1]
        call('stride .035 0 5')
        wait(lambda:state.get('posture')=='walking')
        wait(lambda:state.get('posture')=='standing' and not state.get('task'),35)
        assert odom[-1].x-start.x>.035
        assert odom[-1].z>.74 and all(state['support']) and not state['fault']
        call('estop')
        wait(lambda:state['fault'])
        call('walk',False)
        call('reset')
        wait(lambda:not state['fault'])
        assert mission.wait_for_server(timeout_sec=10)
        goal = mission.send_goal_async(Mission.Goal(task='deliver'))
        wait(goal.done)
        assert goal.result().accepted
        outcome = goal.result().get_result_async()
        wait(outcome.done,1150)
        assert outcome.result().result.completed, outcome.result().result.detail
        wait(lambda:not state['held'] and not state['task'])
        assert math.hypot(odom[-1].x,odom[-1].y-2.2)<.15
    finally:
        if cmd.service_is_ready():
            f = cmd.call_async(Command.Request(text='stop'))
            rclpy.spin_until_future_complete(node,f,timeout_sec=2)
        node.destroy_node()
        rclpy.try_shutdown()
