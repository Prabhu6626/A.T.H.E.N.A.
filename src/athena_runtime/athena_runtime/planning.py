"""MoveIt plan-only client. The supervisor owns execution and all motion holds."""
import math

from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, BoundingVolume, CollisionObject,
                             Constraints, JointConstraint, OrientationConstraint, PositionConstraint)
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header


def box(name, frame, dimensions, xyz):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float,xyz)
    pose.orientation.w = 1.
    return CollisionObject(id=name,header=Header(frame_id=frame),
        primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=list(map(float,dimensions)))],
        primitive_poses=[pose],operation=CollisionObject.ADD)


class Planner:
    def __init__(self,node,lab):
        self.client = ActionClient(node,MoveGroup,'/move_action')
        self.obstacles = [box(f'fixture_{i}','odom',b[3:],b[:3]) for i,b in enumerate(lab['boxes'])]
        self.generation = 0
        self.result = None
        self.handle = None

    def cancel(self):
        self.generation += 1
        if self.handle is not None:
            self.handle.cancel_goal_async()
        self.handle = None
        self.result = None

    def start(self, group, held, xyz=None, targets=None):
        self.cancel()
        if not self.client.server_is_ready():
            raise ValueError('move_group unavailable')
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.pipeline_id = 'ompl'
        req.allowed_planning_time = 4.
        req.num_planning_attempts = 4
        req.max_velocity_scaling_factor = .20
        req.max_acceleration_scaling_factor = .17
        req.start_state.is_diff = True
        con = Constraints()
        if targets is not None:
            con.joint_constraints = [JointConstraint(joint_name=n,position=float(a),
                tolerance_above=.014,tolerance_below=.014,weight=1.) for n,a in targets.items()]
        else:
            link = group.split('_')[0]+'_wrist_pitch_link'
            target = box('target','pelvis',[.012]*3,xyz)
            con.position_constraints = [PositionConstraint(header=target.header,link_name=link,weight=1.,
                constraint_region=BoundingVolume(primitives=target.primitives,primitive_poses=target.primitive_poses))]
            orient = OrientationConstraint(header=target.header,link_name=link,weight=1.,
                absolute_x_axis_tolerance=.19,absolute_y_axis_tolerance=.19,absolute_z_axis_tolerance=.19)
            orient.orientation.x = -math.sqrt(.5)
            orient.orientation.w = math.sqrt(.5)
            con.orientation_constraints = [orient]
        req.goal_constraints = [con]
        goal.planning_options.plan_only = True
        scene = goal.planning_options.planning_scene_diff
        scene.is_diff = scene.robot_state.is_diff = True
        scene.world.collision_objects = self.obstacles
        if held:
            link = 'right_wrist_pitch_link'
            payload = box('carrier',link,[.055,.10,.045],[.05,.0,-.045])
            scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
                link_name=link,object=payload,touch_links=[link]+[
                    'right_'+digit+'_'+part+'_link' for digit in ('thumb','index','middle','ring','little')
                    for part in ('base','middle','tip')])]
        token = self.generation
        future = self.client.send_goal_async(goal)
        future.add_done_callback(lambda f:self.accepted(f,token))

    def accepted(self,future,token):
        try:
            h = future.result()
            if not h.accepted:
                if token==self.generation:
                    self.result = 'planner rejected goal'
                return
            if token!=self.generation:
                h.cancel_goal_async()
                return
            self.handle = h
            h.get_result_async().add_done_callback(lambda f:self.finished(f,token))
        except Exception as error:
            if token==self.generation:
                self.result = str(error)

    def finished(self,future,token):
        if token!=self.generation:
            return
        try:
            r = future.result().result
            self.result = (r.planned_trajectory.joint_trajectory if r.error_code.val==1
                           else f'MoveIt returned {r.error_code.val}')
        except Exception as error:
            self.result = str(error)
        self.handle = None
