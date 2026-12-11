"""Opt-in destructive-to-simulation acceptance case. Use a fresh lab instance."""
from collections import deque
import json
import math
import os
import time

import pytest
import rclpy
from athena_interfaces.action import Mission
from athena_interfaces.srv import Command
from athena_runtime.common import angle, attitude, read_config, seconds
from controller_manager_msgs.srv import ListControllers
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

pytestmark = pytest.mark.skipif(os.environ.get('ATHENA_LIVE')!='1',reason='requires a fresh running lab')


def test_commissioning_sequence():
    rclpy.init()
    node = rclpy.create_node('athena_acceptance')
    state,pos,odom,truth = {},{},deque(maxlen=1),deque(maxlen=1)
    support_history,carrier_samples,latch_history = set(),deque(maxlen=40),deque(maxlen=40)
    delivery = {}
    last_status_stamp = None
    def status(msg):
        nonlocal last_status_stamp
        state.update(json.loads(msg.data))
        support_history.add(tuple(state['support']))
        if truth:
            last_status_stamp = seconds(truth[-1].header.stamp)
    def reference(msg):
        carrier_samples.append(msg)
        if delivery:
            p = msg.pose.pose.position
            if abs(p.y+.21)<.2:
                delivery['pickup_peak'] = max(delivery['pickup_peak'],p.z)
            if .65<p.y<1.55 and p.z>.5 and state.get('held'):
                delivery['transport'] = True
    node.create_subscription(String,'/athena/status',status,10)
    node.create_subscription(JointState,'/joint_states',lambda m:pos.update(zip(m.name,m.position)),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',lambda m:odom.append(m.pose.pose),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/sim/reference/pelvis',lambda m:truth.append(m),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/sim/reference/carrier',reference,qos_profile_sensor_data)
    node.create_subscription(Bool,'/latch/engaged',lambda m:latch_history.append(m.data),5)
    latch_request = node.create_publisher(Bool,'/latch/request',2)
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
        wait(lambda:state.get('posture')=='standing' and last_status_stamp is not None
             and len(pos)==56 and odom and truth and carrier_samples,70)
        assert manager.wait_for_service(timeout_sec=5)
        f = manager.call_async(ListControllers.Request())
        wait(f.done)
        active = {c.name for c in f.result().controller if c.state=='active'}
        assert {'joint_state_broadcaster','legs_controller','head_controller','left_arm_controller',
                'right_arm_controller','left_hand_controller','right_hand_controller'}<=active
        standing_start = previous_sample = seconds(truth[-1].header.stamp)
        def standing_for_one_minute():
            nonlocal previous_sample
            msg = truth[-1]
            stamp = seconds(msg.header.stamp)
            assert 0 <= stamp-previous_sample < .35 and stamp-last_status_stamp < .5
            previous_sample = stamp
            roll,pitch,_ = attitude(msg.pose.pose.orientation)
            assert msg.pose.pose.position.z > .74 and max(abs(roll),abs(pitch)) < .14
            assert state['posture']=='standing' and not state['fault']
            assert all(state['support']) and state['margin']>0.
            return stamp-standing_start >= 60.
        wait(standing_for_one_minute,240)
        for q,j,target in [('head .32 .18','neck_yaw',.32),('arm left ready','left_elbow_pitch',-1.05),
                           ('hand right fist','right_middle_middle',1.24),
                           ('hand right open','right_middle_middle',0.)]:
            call(q)
            wait(lambda:not state.get('task') and abs(pos[j]-target)<.09)
        call('arm both home')
        wait(lambda:abs(pos['left_elbow_pitch']+.10)<.09 and not state['task'])
        for v,w in ((.035,0.),(-.035,0.),(0.,.08),(0.,-.08)):
            start = truth[-1].pose.pose
            start_steps = state['steps']
            support_history.clear()
            call(f'stride {v} {w} 5')
            wait(lambda:state.get('posture')=='walking')
            wait(lambda:state.get('posture')=='standing' and not state.get('task'),35)
            end = truth[-1].pose.pose
            yaw = attitude(start.orientation)[2]
            forward = (end.position.x-start.position.x)*math.cos(yaw)+(end.position.y-start.position.y)*math.sin(yaw)
            if v:
                assert .045 < math.copysign(1.,v)*forward < .32
            else:
                rotation = angle(attitude(end.orientation)[2]-yaw)
                assert .12 < math.copysign(1.,w)*rotation < .75
            assert end.position.z>.74 and all(state['support']) and not state['fault']
            assert math.hypot(end.position.x-odom[-1].position.x,end.position.y-odom[-1].position.y)<.15
            assert state['steps']>=start_steps+2
            assert {(False,True),(True,False)} <= support_history
        call('stride .035 0 60')
        wait(lambda:state['posture']=='walking' and sum(state['support'])==1)
        stop_stamp = seconds(truth[-1].header.stamp)
        stop_steps = state['steps']
        call('stop')
        wait(lambda:state['posture']=='standing' and not state['task'] and seconds(truth[-1].header.stamp)>stop_stamp)
        assert all(state['support']) and not state['fault']
        assert 1 <= state['steps']-stop_steps <= 2
        stopped = truth[-1]
        stopped_at = seconds(stopped.header.stamp)
        assert stopped_at-stop_stamp < 4.5
        def remains_still():
            current = truth[-1].pose.pose
            rest = stopped.pose.pose
            assert all(state['support']) and state['posture']=='standing' and not state['fault']
            assert math.hypot(current.position.x-rest.position.x,current.position.y-rest.position.y)<.025
            assert abs(angle(attitude(current.orientation)[2]-attitude(rest.orientation)[2]))<.05
            return seconds(truth[-1].header.stamp)-stopped_at >= .5
        wait(remains_still)
        # Separate from the detector and task supervisor: request an attachment
        # in free space and observe repeated simulator acknowledgements.
        wait(lambda:latch_request.get_subscription_count()>0)
        latch_history.clear()
        latch_request.publish(Bool(data=True))
        wait(lambda:len(latch_history)>=8)
        assert not any(latch_history)
        call('estop')
        wait(lambda:state['fault'])
        call('walk',False)
        call('reset')
        wait(lambda:not state['fault'])
        assert mission.wait_for_server(timeout_sec=10)
        baseline = carrier_samples[-1].pose.pose.position
        assert math.dist((baseline.x,baseline.y,baseline.z),(.355,-.21,1.06))<.02
        delivery.update(pickup_peak=baseline.z,transport=False)
        goal = mission.send_goal_async(Mission.Goal(task='deliver'))
        wait(goal.done)
        assert goal.result().accepted
        outcome = goal.result().get_result_async()
        wait(outcome.done,1150)
        assert outcome.result().result.completed, outcome.result().result.detail
        wait(lambda:not state['held'] and not state['task'])
        final_pelvis = truth[-1].pose.pose.position
        assert math.hypot(final_pelvis.x,final_pelvis.y-2.2)<.15
        assert delivery['pickup_peak']-baseline.z>=.075 and delivery['transport']
        finished = seconds(carrier_samples[-1].header.stamp)
        wait(lambda:seconds(carrier_samples[-1].header.stamp)>finished+.55)
        target = read_config('athena_simulation','lab.json')['drop_sites']['delivery']
        settled = [m for m in carrier_samples if seconds(m.header.stamp)>finished]
        assert len(settled)>=5
        for sample in settled:
            p,v = sample.pose.pose.position,sample.twist.twist.linear
            assert math.hypot(p.x-target[0],p.y-target[1])<.065
            assert abs(p.z-target[2])<.018 and math.hypot(v.x,v.y,v.z)<.025
    finally:
        if cmd.service_is_ready():
            f = cmd.call_async(Command.Request(text='stop'))
            rclpy.spin_until_future_complete(node,f,timeout_sec=2)
        node.destroy_node()
        rclpy.try_shutdown()
