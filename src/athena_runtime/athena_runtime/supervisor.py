"""Single writer for operator, navigation and mission trajectories."""
import json
import math
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as SENSOR
from rclpy.task import Future
from rclpy.time import Time
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener, TransformException
import tf2_geometry_msgs  # registers PointStamped with TF2
from trajectory_msgs.msg import JointTrajectory

from athena_interfaces.action import Mission
from athena_interfaces.srv import Command
from .balance import BodyMass
from .common import attitude, clip, fingers, read_config, seconds, trajectory
from .gait import Gait
from .navigation import Navigator
from .planning import Planner
from .tasks import decode, ROUTES


class Supervisor(Node):
    def __init__(self):
        super().__init__('athena_supervisor')
        self.inventory = read_config('athena_description','joints.json')
        lab = read_config('athena_simulation','lab.json')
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
        self.target = self.create_publisher(PointStamped,'/athena/target',2)
        self.positions,self.seen,self.markers = {},{},{}
        self.roll = self.pitch = 0.
        self.pose = None
        self.stance_pose = None
        self.held = False
        self.carry_expected = False
        self.pending_markers = {}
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
        self.create_subscription(Imu,'/imu',self.imu,SENSOR)
        self.create_subscription(JointState,'/joint_states',self.joints,SENSOR)
        self.create_subscription(Odometry,'/odom',self.odom,SENSOR)
        self.create_subscription(LaserScan,'/scan',self.scan,SENSOR)
        self.create_subscription(Bool,'/latch/engaged',self.engaged,5)
        for side in ('left','right'):
            self.create_subscription(Contacts,'/contacts/'+side+'_sole',
                lambda m,k=side:self.contact(k,m),SENSOR)
        for name in ('carrier','guide','worktop'):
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
        self.positions = dict(zip(m.name,m.position))
        if all(n in self.positions and math.isfinite(self.positions[n])
               for joints in self.inventory.values() for n in joints):
            self.seen['joints'] = seconds(m.header.stamp)
        else:
            self.seen.pop('joints',None)

    def contact(self,key,m):
        if any(c.positions or c.depths for c in m.contacts):
            self.seen[key] = seconds(m.header.stamp)

    def marker(self,key,m):
        self.pending_markers[key] = m

    def resolve_markers(self):
        # The image can arrive one TF publication before its stamped transform.
        for key,m in list(self.pending_markers.items()):
            if self.now()-seconds(m.header.stamp)>.35:
                del self.pending_markers[key]
                continue
            if self.transform_marker(key,m):
                del self.pending_markers[key]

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
        if m.header.frame_id!='odom':
            return
        p = m.pose.position
        goal = (p.x,p.y,attitude(m.pose.orientation)[2])
        if all(map(math.isfinite,goal)) and abs(p.x)<5 and abs(p.y)<4.5:
            try:
                self.begin('goal',[('nav',goal)])
            except ValueError as error:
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
            if not self.held:
                raise ValueError('place requires an engaged carrier')
            yy = 2.2 if arg=='delivery' else min((0.,2.2),key=lambda y:abs(y-self.pose[1]))
            self.drop = self.point((.355,yy-.38,1.061),'odom')
        elif op=='reach':
            dropping = arg in ('drop','above_drop','retreat')
            a = self.local(self.drop if dropping else self.object)
            # Optical observation lies on the near face. Palm normal points +X.
            dx = {'approach':-.09,'touch':-.023,'lift':-.035,'above_drop':-.05,
                  'drop':-.052,'retreat':-.13}[arg]
            dz = {'lift':.14,'above_drop':.14,'retreat':.09}.get(arg,0.)
            self.plan('right_arm',xyz=(a.x+dx,a.y+.044,a.z+dz))
        elif op=='latch':
            if not self.fresh('latch',.5):
                raise ValueError('latch telemetry unavailable')
            if not arg:
                self.carry_expected = False
            self.deadline = t+1.2
        self.active = True

    def plan(self,group,**kwargs):
        if 'xyz' in kwargs:
            m = self.point(kwargs['xyz'],'pelvis')
            m.header.stamp = self.get_clock().now().to_msg()
            self.target.publish(m)
        self.planner.start(group,self.held,**kwargs)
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
            a,b = observed.point,self.drop.point
            return math.dist((a.x,a.y,a.z),(b.x,b.y,b.z))<.085 and not self.held
        if op=='latch':
            self.latch.publish(Bool(data=arg))
            if self.fresh('latch',.3) and self.held==arg:
                self.carry_expected = arg
                return True
            return False
        if self.pending_plan:
            result = self.planner.result
            if result is None:
                return False
            if isinstance(result,str) or not result.points:
                raise ValueError(str(result))
            self.pending_plan = False
            self.targets = dict(zip(result.joint_names,result.points[-1].positions))
            self.busy_until = t+seconds(result.points[-1].time_from_start)
            self.deadline = self.busy_until+3
            for g in ('left_arm','right_arm'):
                names = list(self.inventory[g])
                if not set(names)<=set(result.joint_names):
                    continue
                indices = [result.joint_names.index(n) for n in names]
                from copy import deepcopy
                out = deepcopy(result)
                out.joint_names = names
                out.header.stamp = Time().to_msg()
                for pt in out.points:
                    for field in ('positions','velocities','accelerations','effort'):
                        data = getattr(pt,field)
                        if len(data):
                            setattr(pt,field,[data[i] for i in indices])
                self.outputs[g].publish(out)
        return t>=self.busy_until and all(abs(self.positions[n]-v)<.09 for n,v in self.targets.items())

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
            elif self.carry_expected and (not self.held or not self.fresh('latch',.5)):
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
                        roll=self.roll,pitch=self.pitch,support=contacts,margin=self.margin)
            self.status.publish(String(data=json.dumps(info)))
            if self.mission_handle and self.mission_handle.is_active and self.steps:
                self.mission_handle.publish_feedback(Mission.Feedback(stage=stage,progress=info['progress']))

    def advance(self,t,dt,contacts):
        if self.mission_handle and self.mission_handle.is_cancel_requested:
            self.stop(reason='mission canceled')
        if t-self.last_status>=.12:
            center,transforms = self.mass.center(self.positions)
            msg = self.point(center,'pelvis')
            msg.header.stamp = self.get_clock().now().to_msg()
            self.com.publish(msg)
            soles = [transforms[s+'_ankle_roll_link'][1] for s,on in zip(('left','right'),contacts) if on]
            if soles:
                feet = [transforms[s+'_ankle_roll_link'][1] for s in ('left','right')]
                mid = (feet[0]+feet[1])/2
                tx,ty,yaw = self.pose
                self.stance_pose = (tx+math.cos(yaw)*mid[0]-math.sin(yaw)*mid[1],
                                    ty+math.sin(yaw)*mid[0]+math.cos(yaw)*mid[1],yaw)
                h = center[2]-min(p[2] for p in soles)+.08
                x,y = center[0]+h*math.sin(self.pitch),center[1]-h*math.sin(self.roll)
                self.sole_margins = [min(x-(p[0]-.09),p[0]+.178-x,
                                         y-(p[1]-.066),p[1]+.066-y) for p in feet]
                self.margin = min(x-min(p[0]-.09 for p in soles),max(p[0]+.178 for p in soles)-x,
                                  y-min(p[1]-.066 for p in soles),max(p[1]+.066 for p in soles)-y)
        v,w = self.velocity if t<self.until else (0.,0.)
        if self.steps:
            op,arg = self.steps[self.index]
            stationary = op not in ('nav','follow','stride')
            if stationary and self.active and (not all(contacts) or self.margin<.008 or max(abs(self.pitch),abs(self.roll))>.17):
                raise ValueError('standing manipulation interlock')
            if not self.active:
                if not stationary or (all(contacts) and not self.gait.active and self.margin>.012):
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
            if self.margin < .012 or max(abs(self.roll),abs(self.pitch))>.16:
                raise ValueError('insufficient standing margin for first step')
            if self.held and not self.fresh('latch',.4):
                raise ValueError('carrier state unavailable')
        try:
            q = self.gait.update(dt,v,w,contacts,self.roll,self.pitch,self.sole_margins)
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
