"""Single writer for operator, navigation and mission trajectories."""
from copy import deepcopy
import json
import math
import rclpy
from geometry_msgs.msg import Point32, PointStamped, PolygonStamped, Pose, PoseStamped, Quaternion, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from rclpy.task import Future
from rclpy.duration import Duration
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs  # registers PointStamped with TF2
from trajectory_msgs.msg import JointTrajectory

from athena_interfaces.action import Mission
from athena_interfaces.srv import Command
from .balance import BodyMass
from .common import attitude, clip, fingers, floor_contact, read_config, seconds, trajectory
from .gait import Gait
from .navigation import Navigator
from .planning import Planner, wrist_for_payload
from .tasks import decode, ROUTES


RELEASE_GAP = .012  # metres above the carrier's surveyed resting centre


class Supervisor(Node):
    def __init__(self):
        super().__init__('athena_supervisor')
        self.inventory = read_config('athena_description','joints.json')
        lab = read_config('athena_simulation','lab.json')
        self.drop_sites = lab['drop_sites']
        self.payload_mass = lab['carrier']['mass']
        self.nav = Navigator(lab)
        self.planner = Planner(self,lab)
        self.mass = BodyMass()
        self.gait = Gait()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf,self)
        self.outputs = {g:self.create_publisher(JointTrajectory,'/'+g+'_controller/joint_trajectory',3)
                        for g in self.inventory}
        self.latch = self.create_publisher(Bool,'/latch/request',2)
        self.status = self.create_publisher(String,'/athena/status',8)
        self.path = self.create_publisher(Path,'/athena/path',2)
        self.com = self.create_publisher(PointStamped,'/athena/com',2)
        self.polygon = self.create_publisher(PolygonStamped,'/athena/support_polygon',2)
        self.target = self.create_publisher(PointStamped,'/athena/target',2)
        self.positions,self.seen,self.markers = {},{},{}
        self.roll = self.pitch = 0.
        self.pose = None
        self.stance_pose = None
        self.held = False
        self.carrier_contact = False
        self.grasp_pose = self.carrier_pose = None
        self.source_height = self.lift_since = None
        self.lift_proven = False
        self.release_time = None
        self.carry_expected = False
        self.pending_markers = {key: {} for key in ('carrier','guide','worktop')}
        self.armed = False
        self.shutdown_pending = False
        self.fault = ''
        self.mode = 'waiting'
        self.detail = 'waiting for sensors'
        self.speed = .038
        self.velocity = (0.,0.)
        self.until = self.last_tick = self.nav_tick = self.last_status = 0.
        self.steps = []
        self.task = ''
        self.index = 0
        self.active = False
        self.mission_handle = self.completion = None
        self.goal_pose = self.object = self.drop = None
        self.targets = {}
        self.busy_until = self.deadline = 0.
        self.stage_motion = (0.,0.)
        self.settled_at = None
        self.margin = -1.
        self.sole_margins = [-1.,-1.]
        self.clearances = [0.,0.]
        self.create_subscription(Imu,'/imu',self.imu,SENSOR)
        self.create_subscription(JointState,'/joint_states',self.joints,SENSOR)
        self.create_subscription(Odometry,'/odom',self.odom,SENSOR)
        self.create_subscription(LaserScan,'/scan',self.scan,SENSOR)
        self.create_subscription(Bool,'/latch/engaged',self.engaged,5)
        self.create_subscription(Bool,'/latch/carrier_contact',self.touching,5)
        self.create_subscription(PoseStamped,'/latch/wrist_to_carrier',self.payload,5)
        self.create_subscription(PoseStamped,'/latch/carrier_pose',self.payload,5)
        for side in ('left','right'):
            self.create_subscription(Contacts,'/contacts/'+side+'_sole',
                lambda m,k=side:self.contact(k,m),SENSOR)
        for name in self.pending_markers:
            self.create_subscription(PointStamped,'/athena/'+name,
                lambda m,k=name:self.marker(k,m),5)
        self.create_subscription(Twist,'/athena/cmd_vel',self.twist,2)
        self.create_subscription(PoseStamped,'/athena/goal',self.goal,2)
        self.create_service(Command,'/athena/command',self.command)
        self.server = ActionServer(self,Mission,'/athena/mission',self.execute,
            goal_callback=self.accept,handle_accepted_callback=self.accepted,
            cancel_callback=lambda h:CancelResponse.ACCEPT)
        self.create_timer(.025,self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def fresh(self,key,age):
        return 0 <= self.now()-self.seen.get(key,-1e9) < age

    def imu(self,m):
        q = m.orientation
        if not .9 < math.hypot(q.x,q.y,q.z,q.w) < 1.1:
            self.seen.pop('imu',None)
            return
        self.roll,self.pitch,_ = attitude(m.orientation)
        self.seen['imu'] = seconds(m.header.stamp)

    def odom(self,m):
        p = m.pose.pose
        q = p.orientation
        if (not .9 < math.hypot(q.x,q.y,q.z,q.w) < 1.1 or
                not all(map(math.isfinite,(p.position.x,p.position.y,p.position.z)))):
            self.seen.pop('odom',None)
            return
        self.pose = (p.position.x,p.position.y,attitude(p.orientation)[2])
        self.seen['odom'] = seconds(m.header.stamp)

    def scan(self,m):
        if self.pose and m.ranges and math.isfinite(m.angle_increment) and m.angle_increment>0:
            self.nav.scan(m,self.pose)
            self.seen['scan'] = seconds(m.header.stamp)

    def joints(self,m):
        positions = dict(zip(m.name,m.position))
        if (len(positions) != len(m.name) or len(m.name) != len(m.position) or
                any(not math.isfinite(positions.get(n,math.nan))
                    for group in self.inventory.values() for n in group)):
            self.seen.pop('joints',None)
            return
        # A fault hold needs a complete measured target for every controller.
        self.positions = positions
        self.seen['joints'] = seconds(m.header.stamp)

    def contact(self,key,m):
        if floor_contact(m):
            self.seen[key] = seconds(m.header.stamp)

    def marker(self,key,m):
        stamp = seconds(m.header.stamp)
        if stamp <= self.seen.get(key,0.) or not all(map(math.isfinite,(m.point.x,m.point.y,m.point.z))):
            return
        pending = self.pending_markers[key]
        pending[stamp] = m
        if len(pending)>8:  # 350 ms of observations from the 20 Hz camera
            del pending[min(pending)]

    def resolve_markers(self):
        now = self.now()
        for key,pending in self.pending_markers.items():
            for stamp in sorted(pending,reverse=True):
                age = now-stamp
                if abs(age)>.35 or stamp<=self.seen.get(key,0.):
                    del pending[stamp]
                elif age>=0 and self.transform_marker(key,pending[stamp]):
                    del pending[stamp]

    def transform_marker(self,key,m):
        try:
            self.markers[key] = self.tf.transform(m,'odom')
            self.seen[key] = seconds(m.header.stamp)
            return True
        except TransformException:
            return False

    def engaged(self,m):
        self.held = m.data
        self.seen['latch'] = self.now()
        if not m.data:
            self.lift_proven = False
            self.lift_since = self.source_height = None

    def touching(self,m):
        self.carrier_contact = m.data
        self.seen['palm_contact'] = self.now()

    def payload(self,m):
        p,q = m.pose.position,m.pose.orientation
        if (not all(map(math.isfinite,(p.x,p.y,p.z))) or
                not .999 < math.hypot(q.x,q.y,q.z,q.w) < 1.001):
            return
        stamp = seconds(m.header.stamp)
        if m.header.frame_id=='right_wrist_pitch_link':
            self.grasp_pose = m.pose
            self.seen['grasp_pose'] = stamp
        elif m.header.frame_id=='sim_world':
            previous = self.seen.get('carrier_pose',-1.)
            if stamp <= previous:
                return
            self.carrier_pose = m.pose
            self.seen['carrier_pose'] = stamp
            if self.held and self.source_height is not None and p.z-self.source_height >= .075:
                if self.lift_since is None or stamp-previous > .20:
                    self.lift_since = stamp
                if stamp-self.lift_since >= .15:
                    self.lift_proven = True
            else:
                self.lift_since = None

    def supports(self):
        return [self.fresh(k,.13) for k in ('left','right')]

    def safe(self):
        return self.armed and not self.fault

    def hold(self):
        self.planner.cancel()
        for g,names in self.inventory.items():
            if all(n in self.positions for n in names):
                self.outputs[g].publish(trajectory(names,[self.positions[n] for n in names],.08))

    def finish(self,success,detail):
        self.steps = []
        self.active = False
        self.task = ''
        self.goal_pose = None
        self.velocity = self.stage_motion = (0.,0.)
        self.until = 0.
        self.detail = detail
        self.planner.cancel()
        if self.completion is not None and not self.completion.done():
            self.completion.set_result(Mission.Result(completed=success,detail=detail))

    def stop(self,emergency=False,reason='stopped'):
        self.hold()
        self.finish(False,reason)
        if emergency:
            self.fault = reason
            self.gait = Gait()
            self.mode = 'latched'

    def begin(self,name,steps):
        if not self.safe() or self.steps or self.shutdown_pending:
            raise ValueError(self.fault or 'supervisor busy or waiting for sensors')
        self.nav.stations['origin'] = self.pose
        self.settled_at = None
        for op,arg in steps:
            if op=='nav' and isinstance(arg,str) and arg not in self.nav.stations:
                raise ValueError('unknown station')
        self.steps,self.task,self.index,self.active = steps,name,0,False
        self.velocity = (0.,0.)
        self.until = 0.
        self.detail = 'accepted'

    def accept(self,req):
        ok = req.task in ROUTES and self.safe() and not self.shutdown_pending and not self.steps and self.mission_handle is None
        return GoalResponse.ACCEPT if ok else GoalResponse.REJECT

    def accepted(self,h):
        self.mission_handle = h
        self.completion = Future(executor=self.executor)
        try:
            self.begin(h.request.task,list(ROUTES[h.request.task]))
        except ValueError as error:
            self.completion.set_result(Mission.Result(completed=False,detail=str(error)))
        h.execute()

    async def execute(self,h):
        result = await self.completion
        if h.is_cancel_requested:
            h.canceled()
        elif result.completed:
            h.succeed()
        else:
            h.abort()
        self.mission_handle = self.completion = None
        return result

    def twist(self,m):
        if self.safe() and not self.shutdown_pending and not self.steps and all(map(math.isfinite,(m.linear.x,m.angular.z))):
            self.velocity = clip(m.linear.x,-.045,.045),clip(m.angular.z,-.095,.095)
            self.until = self.now()+.40

    def goal(self,m):
        try:
            if m.header.frame_id=='map':
                m = self.tf.transform(m,'odom')
            if m.header.frame_id!='odom':
                raise ValueError('expected a goal in map or odom')
            p,q = m.pose.position,m.pose.orientation
            if not .99 < math.hypot(q.x,q.y,q.z,q.w) < 1.01:
                raise ValueError('goal requires a unit orientation quaternion')
            goal = (p.x,p.y,attitude(q)[2])
            if not all(map(math.isfinite,goal)) or abs(p.x)>=5 or abs(p.y)>=4.5:
                raise ValueError('goal outside the surveyed laboratory')
            self.begin('goal',[('nav',goal)])
        except (ValueError,TransformException) as error:
            self.detail = str(error)

    def command(self,req,res):
        q = req.text.strip().lower().rstrip('.')
        try:
            if q=='estop':
                self.stop(True,q)
            elif q in ('shutdown','safe shutdown'):
                self.stop(reason='closing step for shutdown')
                self.shutdown_pending = True
            elif q in ('stop','stand','stand up'):
                self.stop(reason='return to double support')
            elif q=='reset':
                if not self.fault:
                    raise ValueError('reset requires a latched supervisor')
                if not self.ready() or not all(self.supports()) or max(abs(self.roll),abs(self.pitch))>.14:
                    raise ValueError('reset requires upright fresh double support')
                self.fault = ''
                self.shutdown_pending = False
                self.gait = Gait()
                self.detail = 'standing control enabled'
            elif q.startswith('speed '):
                v = float(q.split()[1])
                if not .008<=v<=.045:
                    raise ValueError('speed range 0.008 to 0.045 m/s')
                self.speed = v
            elif q in ('walk','walk forward','back','left','turn left','right','turn right'):
                w = .084 if 'left' in q else -.084 if 'right' in q else 0.
                v = 0. if w else (-self.speed if q=='back' else self.speed)
                self.begin(q,[('stride',(v,w,3.2))])
            else:
                self.begin(q,decode(q,self.inventory,self.positions))
            res.accepted,res.detail = True,self.detail
        except (ValueError,KeyError,IndexError) as error:
            res.accepted,res.detail = False,str(error)
        return res

    def send(self,g,values,duration):
        names = self.inventory[g]
        if len(names)!=len(values) or any(not lim[0]<=v<=lim[1] for lim,v in zip(names.values(),values)):
            raise ValueError('requested posture outside limits')
        self.targets = dict(zip(names,values))
        self.outputs[g].publish(trajectory(names,values,duration))
        self.busy_until = self.now()+duration

    def point(self,xyz,frame):
        m = PointStamped()
        m.header.frame_id = frame
        m.point.x,m.point.y,m.point.z = map(float,xyz)
        return m

    def local(self,point):
        # Goal is fixed in the world. Use the current stance transform.
        m = self.point((point.point.x,point.point.y,point.point.z),'odom')
        return self.tf.transform(m,'pelvis').point

    def start_stage(self,op,arg,t):
        self.deadline = t+(420 if op=='nav' else 86400 if op=='follow' else 80 if op=='stride' else 16)
        self.targets = {}
        self.busy_until = t
        self.planner.cancel()
        self.pending_plan = False
        self.stage_motion = (0.,0.)
        self.stage_started = t
        if op=='nav':
            self.goal_pose = self.nav.stations[arg] if isinstance(arg,str) else arg
        elif op=='stride':
            self.busy_until = t+arg[2]
        elif op=='head':
            self.send('head',arg,1.0)
        elif op=='hand':
            if arg[0]=='right' and self.held and arg[1] in ('open','release'):
                raise ValueError('release latch before opening')
            self.send(arg[0]+'_hand',fingers(arg[1]),.75)
        elif op=='close_carrier':
            if self.held or not (self.carrier_contact and self.fresh('palm_contact',.2)):
                raise ValueError('grasp requires fresh right palm contact with the carrier')
            self.send('right_hand',fingers('power'),.75)
            self.deadline = t+2.
        elif op=='joint':
            g,n,v = arg
            values = {j:self.positions[j] for j in self.inventory[g]}
            values[n] = v
            if g.endswith('_arm'):
                self.plan(g,targets=values)
            else:
                self.send(g,values.values(),1.)
        elif op in ('rest','ready','carry'):
            side = 'right' if op=='carry' else arg
            targets = {}
            for hand in (('left','right') if side=='both' else (side,)):
                vals = [0,.08 if hand=='left' else -.08,0,-.10,0,0] if op=='rest' else [-.22,.16 if hand=='left' else -.16,0,-1.05,0,-.15]
                targets.update(zip(self.inventory[hand+'_arm'],vals))
            self.plan('both_arms' if side=='both' else side+'_arm',targets=targets)
        elif op=='cartesian':
            self.plan(arg[0]+'_arm',xyz=arg[1])
        elif op=='drop_site':
            if not self.held or not self.fresh('grasp_pose',.25):
                raise ValueError('place requires an engaged carrier')
            site = arg if arg in self.drop_sites else min(self.drop_sites,
                key=lambda s:math.dist(self.pose[:2],self.nav.stations[s][:2]))
            if math.dist(self.pose[:2],self.nav.stations[site][:2])>.24:
                raise ValueError('place requires a stance at a designated bench')
            self.drop = self.point(self.drop_sites[site],'odom')
            self.drop_grasp = deepcopy(self.grasp_pose)
        elif op=='touch':
            self.touch_offsets = iter((-.031,-.023,-.015,-.009))
            self.plan_touch()
        elif op=='reach':
            if arg=='approach':
                a = self.local(self.object)
                self.plan('right_arm',xyz=(a.x-.09,a.y+.044,a.z))
            else:
                if arg=='lift':
                    if not self.held or not self.fresh('grasp_pose',.25):
                        raise ValueError('missing measured carrier pose for lift')
                    measured = PoseStamped(pose=self.grasp_pose)
                    measured.header.frame_id = 'right_wrist_pitch_link'
                    desired = self.tf.transform(measured,'odom').pose
                    desired.position.z += .14
                    grasp = self.grasp_pose
                else:
                    desired = Pose(position=deepcopy(self.drop.point),orientation=Quaternion(w=1.))
                    desired.position.z += {'above_drop':.14,'drop':RELEASE_GAP,'retreat':.12}[arg]
                    if arg=='retreat':
                        desired.position.x -= .105
                    grasp = self.drop_grasp
                wrist = wrist_for_payload(desired,grasp)
                p = wrist.position
                self.plan('right_arm',xyz=(p.x,p.y,p.z),orientation=wrist.orientation,frame='odom',
                          orientation_tolerance=.06 if arg=='drop' else .19)
        elif op=='latch':
            self.request_latch(arg,t)
        elif op=='release_at_site':
            self.release_time = None
            self.deadline = t+2.
        elif op=='verify_lift':
            self.deadline = t+1.
        elif op=='verify':
            self.placement_start = self.placement_anchor = None
            self.placement_last = -1.
        self.active = True

    def request_latch(self,engage,t):
        if not self.fresh('latch',.5):
            raise ValueError('latch telemetry unavailable')
        if engage and not (self.carrier_contact and self.fresh('palm_contact',.2)):
            raise ValueError('target contact lost before latching')
        if not engage:
            self.carry_expected = False
            self.release_time = t
        self.latch.publish(Bool(data=engage))
        self.deadline = t+1.2

    def at_release_pose(self,t):
        if not self.held or not all(self.fresh(key,.25) and self.seen[key]>=self.stage_started
                                    for key in ('grasp_pose','latch')):
            return False
        # The grasp is rigid. Compose it with the latest available wrist TF
        # and check both measurement times before using the resulting pose.
        measured = PoseStamped(pose=self.grasp_pose)
        measured.header.frame_id = 'right_wrist_pitch_link'
        try:
            carrier = self.tf.transform(measured,'odom')
        except TransformException:
            return False
        stamp = seconds(carrier.header.stamp)
        if stamp < self.stage_started or not 0 <= t - stamp < .25:
            return False
        p,q = carrier.pose.position,carrier.pose.orientation
        if not .999 < math.hypot(q.x,q.y,q.z,q.w) < 1.001:
            return False
        site = self.drop.point
        horizontal_error = math.hypot(p.x - site.x, p.y - site.y)
        vertical_alignment = 1. - 2. * (q.x*q.x + q.y*q.y)
        return (horizontal_error <= .015 and 0 <= p.z - site.z <= 2 * RELEASE_GAP
                and vertical_alignment >= math.cos(.15))

    def plan_touch(self):
        offset = next(self.touch_offsets,None)
        if offset is None:
            raise ValueError('right palm did not contact carrier within the approach window')
        a = self.local(self.object)
        self.plan('right_arm',xyz=(a.x+offset,a.y+.044,a.z))

    def plan(self,group,**kwargs):
        if 'xyz' in kwargs:
            m = self.point(kwargs['xyz'],kwargs.get('frame','pelvis'))
            m.header.stamp = self.get_clock().now().to_msg()
            self.target.publish(m)
        if self.held and not self.fresh('grasp_pose',.25):
            raise ValueError('missing measured wrist-to-carrier transform')
        self.planner.start(group,self.grasp_pose if self.held else None,**kwargs)
        self.plan_groups = ('left_arm','right_arm') if group=='both_arms' else (group,)
        self.pending_plan = True

    def check_stage(self,op,arg,t):
        if op in ('nav','follow'):
            if not self.fresh('scan',.45) or not self.fresh('odom',.35):
                self.stage_motion = (0.,0.)
                return False
            if op=='follow':
                if not self.fresh('guide',.48):
                    self.stage_motion = (0.,0.)
                    return False
                q = self.markers['guide'].point
                dx,dy = q.x-self.pose[0],q.y-self.pose[1]
                dist = math.hypot(dx,dy)
                if dist<1.15:
                    self.stage_motion = (0.,0.)
                    return False
                self.goal_pose = (q.x-dx/dist,q.y-dy/dist,math.atan2(dy,dx))
            if t>=self.nav_tick:
                self.nav_tick = t+.22
                v,w,done = self.nav.velocity(self.stance_pose or self.pose,self.goal_pose)
                self.stage_motion = (v,w)
                self.publish_path()
                if done and not self.gait.active and op=='nav':
                    return True
            return False
        if op=='stride':
            self.stage_motion = arg[:2] if t<self.busy_until else (0.,0.)
            return t>=self.busy_until and not self.gait.active
        if op in ('observe','verify'):
            if not self.fresh('carrier',.4):
                return False
            observed = self.markers['carrier']
            if op=='observe':
                if self.held:
                    raise ValueError('already holding a carrier')
                if not self.fresh('worktop',.6):
                    return False
                surface = self.markers['worktop'].point
                if not (.005 < observed.point.z-surface.z < .14 and
                        math.hypot(observed.point.x-surface.x,observed.point.y-surface.y)<1.0):
                    return False
                self.object = observed
                return True
            stamp = self.seen['carrier']
            if stamp <= self.placement_last:
                return False
            previous,self.placement_last = self.placement_last,stamp
            a,b = observed.point,self.drop.point
            point = (a.x,a.y,a.z)
            if (self.held or not self.fresh('latch',.25) or self.release_time is None or
                    stamp <= max(self.release_time,self.stage_started) or not self.fresh('worktop',.4) or
                    abs(stamp-self.seen['worktop'])>.15 or math.dist(point,(b.x,b.y,b.z))>=.085):
                self.placement_start = None
                return False
            surface = self.markers['worktop'].point
            if not (.005 < a.z-surface.z < .135 and math.hypot(a.x-surface.x,a.y-surface.y)<1.):
                self.placement_start = None
                return False
            if (self.placement_start is None or stamp-previous>.25 or
                    math.dist(point,self.placement_anchor)>.018):
                self.placement_start,self.placement_anchor = stamp,point
            return stamp-self.placement_start >= .30
        if op=='touch' and self.carrier_contact and self.fresh('palm_contact',.15):
            self.planner.cancel()
            self.pending_plan = False
            self.send('right_arm',[self.positions[n] for n in self.inventory['right_arm']],.08)
            return True
        if op=='close_carrier':
            flexed = [max(self.positions['right_'+digit+'_'+part] for part in ('base','middle','tip'))
                      for digit in ('thumb','index','middle','ring','little')]
            return (t>=self.busy_until and self.carrier_contact and self.fresh('palm_contact',.15)
                    and flexed[0]>.12 and sum(a>.18 for a in flexed[1:])>=2)
        if op=='release_at_site':
            if self.release_time is None:
                if self.at_release_pose(t):
                    self.request_latch(False,t)
                return False
            arg = False
        if op in ('latch','release_at_site'):
            requested_at = self.stage_started if arg else self.release_time
            if self.seen.get('latch',-1.)<=requested_at or not self.fresh('latch',.25) or self.held!=arg:
                return False
            if arg:
                if not all(self.fresh(k,.25) and self.seen[k]>=self.stage_started
                           for k in ('carrier_pose','grasp_pose')):
                    return False
                self.source_height = self.carrier_pose.position.z
                self.lift_since,self.lift_proven = None,False
            self.carry_expected = arg
            return True
        if op=='verify_lift':
            return self.held and self.fresh('carrier_pose',.25) and self.lift_proven
        if self.pending_plan:
            result = self.planner.result
            if result is None:
                return False
            if isinstance(result,str):
                raise ValueError(str(result))
            self.pending_plan = False
            self.execute_trajectory(result,t)
        done = t>=self.busy_until and all(abs(self.positions[n]-v)<.09 for n,v in self.targets.items())
        if done and op=='touch':
            self.plan_touch()
            return False
        return done

    def execute_trajectory(self,result,t):
        names = list(result.joint_names)
        limits = {n:lim for g in self.plan_groups for n,lim in self.inventory[g].items()}
        if len(names)!=len(limits) or set(names)!=set(limits) or not result.points:
            raise ValueError('MoveIt trajectory does not cover the requested joints')
        previous = -1.
        for p in result.points:
            stamp = seconds(p.time_from_start)
            if stamp<0 or stamp<=previous or len(p.positions)!=len(names):
                raise ValueError('invalid trajectory time or position vector')
            if any(not limits[n][0]-.0001<=a<=limits[n][1]+.0001 for n,a in zip(names,p.positions)):
                raise ValueError('planned joint outside limits')
            for field in (p.velocities,p.accelerations,p.effort):
                if len(field) and (len(field)!=len(names) or not all(map(math.isfinite,field))):
                    raise ValueError('invalid trajectory derivatives')
            previous = stamp
        if any(abs(self.positions[n]-a)>.14 for n,a in zip(names,result.points[0].positions)):
            raise ValueError('arm moved away from the planned start state')
        self.targets = dict(zip(names,result.points[-1].positions))
        self.busy_until = t+.10+previous
        self.deadline = self.busy_until+3.
        start = (self.get_clock().now()+Duration(seconds=.10)).to_msg()
        for group in self.plan_groups:
            out = deepcopy(result)
            out.joint_names = list(self.inventory[group])
            out.header.stamp = start
            indices = [names.index(n) for n in out.joint_names]
            for pt in out.points:
                for field in ('positions','velocities','accelerations','effort'):
                    data = getattr(pt,field)
                    if len(data):
                        setattr(pt,field,[data[i] for i in indices])
            self.outputs[group].publish(out)

    def publish_path(self):
        msg = Path()
        msg.header.frame_id = 'odom'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x,y in self.nav.path:
            p = PoseStamped(header=msg.header)
            p.pose.position.x,p.pose.position.y,p.pose.orientation.w = x,y,1.
            msg.poses.append(p)
        self.path.publish(msg)

    def ready(self):
        return all(self.fresh(k,.35) for k in ('imu','joints','odom'))

    def tick(self):
        t = self.now()
        self.resolve_markers()
        dt = clip(t-self.last_tick,0,.05)
        self.last_tick = t
        contacts = self.supports()
        if not self.armed and self.ready() and all(contacts):
            self.armed = True
        if self.armed and not self.fault:
            if not self.ready() or max(abs(self.roll),abs(self.pitch))>.43 or not any(contacts):
                self.stop(True,'sensor loss, unsupported body or excessive tilt')
            elif self.carry_expected and (not self.held or not all(self.fresh(k,.4)
                    for k in ('latch','grasp_pose','carrier_pose'))):
                self.carry_expected = False
                self.stop(True,'carrier attachment lost')
        if self.safe():
            try:
                self.advance(t,dt,contacts)
            except (ValueError,KeyError,TransformException) as error:
                self.stop(reason=str(error))
        if t-self.last_status>=.12:
            self.last_status = t
            stage = str(self.steps[self.index]) if self.steps else 'idle'
            info = dict(posture=self.mode,fault=self.fault,task=self.task,stage=stage,
                        progress=self.index/len(self.steps) if self.steps else 0.,
                        destination=self.goal_pose,held=self.held,detail=self.detail,
                        roll=self.roll,pitch=self.pitch,support=contacts,margin=self.margin,
                        sole_clearance=self.clearances,steps=self.gait.completed_steps,
                        carrier_contact=self.carrier_contact,lift_verified=self.lift_proven)
            self.status.publish(String(data=json.dumps(info)))
            if self.mission_handle and self.mission_handle.is_active and self.steps:
                self.mission_handle.publish_feedback(Mission.Feedback(stage=stage,progress=info['progress']))

    def advance(self,t,dt,contacts):
        if self.mission_handle and self.mission_handle.is_cancel_requested:
            self.stop(reason='mission canceled')
        if t-self.last_status>=.12:
            load = None
            if self.held and self.fresh('grasp_pose',.25):
                p = self.grasp_pose.position
                load = (self.payload_mass,(p.x,p.y,p.z))
            center,transforms = self.mass.center(self.positions,load)
            msg = self.point(center,'pelvis')
            msg.header.stamp = self.get_clock().now().to_msg()
            self.com.publish(msg)
            support = self.mass.support(center,transforms,contacts,self.roll,self.pitch)
            self.margin,self.sole_margins,self.clearances = support.margin,support.sole_margins,support.clearances
            outline = PolygonStamped(header=msg.header)
            outline.polygon.points = [Point32(x=float(x),y=float(y),z=float(z)) for x,y,z in support.polygon]
            self.polygon.publish(outline)
            mid = support.ankle_midpoint
            tx,ty,yaw = self.pose
            self.stance_pose = (tx+math.cos(yaw)*mid[0]-math.sin(yaw)*mid[1],
                                ty+math.sin(yaw)*mid[0]+math.cos(yaw)*mid[1],yaw)
        v,w = self.velocity if t<self.until else (0.,0.)
        if self.steps:
            op,arg = self.steps[self.index]
            stationary = op not in ('nav','follow','stride')
            upright = max(abs(self.pitch),abs(self.roll)) <= .17
            if stationary and self.active and (not all(contacts) or self.margin<.008 or not upright):
                raise ValueError('standing manipulation interlock')
            if not self.active:
                if not stationary or (upright and all(contacts) and not self.gait.active and self.margin>.012):
                    self.start_stage(op,arg,t)
                elif self.settled_at is None:
                    self.settled_at = t
                elif t-self.settled_at>6:
                    raise ValueError('standing support unavailable')
            if self.active:
                self.settled_at = None
                if t>self.deadline:
                    raise ValueError('stage timed out: '+op)
                if self.check_stage(op,arg,t):
                    self.index += 1
                    self.active = False
                    self.stage_motion = (0.,0.)
                    if self.index==len(self.steps):
                        self.finish(True,'completed')
                v,w = self.stage_motion
        if self.held:
            v,w = clip(v,-.021,.021),clip(w,-.05,.05)
        if (v or w) and not self.gait.active:
            if not all(contacts) or self.margin < .012 or max(abs(self.roll),abs(self.pitch))>.16:
                raise ValueError('first step requires upright double support and standing margin')
            if self.held and (not self.fresh('latch',.4) or not self.lift_proven):
                raise ValueError('walking with a carrier requires a measured lift')
        try:
            q = self.gait.update(dt,v,w,contacts,self.roll,self.pitch,self.sole_margins,self.clearances)
        except ValueError as error:
            self.stop(True,str(error))
            return
        self.mode = 'walking' if self.gait.active else 'standing'
        self.outputs['legs'].publish(trajectory(self.inventory['legs'],q,.065))
        if self.shutdown_pending and not self.gait.active and all(contacts):
            self.stop(True,'shutdown')


def main():
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
