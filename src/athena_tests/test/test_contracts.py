"""Target-side cross-package contracts, including actual Xacro expansion."""
import collections
from contextlib import ExitStack
import math
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
from unittest.mock import Mock

import pytest
import numpy as np
import rclpy
import xacro
import yaml
from ament_index_python.resources import get_resource
from domain_coordinator import domain_id
from geometry_msgs.msg import Pose, PoseStamped, TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from athena_runtime.balance import BodyMass, convex_hull, edge_clearance
from athena_runtime.common import read_config, resource
from athena_runtime.gait import Gait
from athena_runtime.navigation import Navigator
from athena_runtime.odometry import PlantedFeet
from athena_runtime.planning import wrist_for_payload
from athena_runtime.supervisor import Supervisor
from athena_runtime.tasks import decode, ROUTES


def test_collada_vertex_and_normal_streams():
    ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
    meshes = list(resource('athena_description', 'meshes').glob('*.dae'))
    assert meshes
    for path in meshes:
        root = ET.parse(path)
        groups = root.findall('.//c:triangles', ns)
        assert groups, path
        for group in groups:
            inputs = group.findall('c:input', ns)
            offsets = [int(item.get('offset')) for item in inputs]
            # Harmonic's importer advances once per input semantic.
            assert {'VERTEX', 'NORMAL'} <= {item.get('semantic') for item in inputs}, path
            assert sorted(offsets) == list(range(len(inputs))), path
            indices = group.findtext('c:p', namespaces=ns).split()
            assert len(indices) == 3 * int(group.get('count')) * len(inputs), path


def test_installed_rviz_profile_and_planned_path():
    profile = yaml.safe_load(resource('athena_bringup', 'config/lab.rviz').read_text())
    manager = profile['Visualization Manager']
    # RViz clears its default toolbar before loading the tools in the saved profile.
    tools = {item['Class']: item for item in manager['Tools']}
    assert 'rviz_default_plugins/MoveCamera' in tools
    assert tools['rviz_default_plugins/SetGoal']['Topic'] == '/athena/goal'

    exported = set()
    index = 'rviz_common__pluginlib__plugin'
    for package in ('rviz_default_plugins', 'rviz_imu_plugin', 'moveit_ros_visualization'):
        entries, prefix = get_resource(index, package)
        for entry in entries.splitlines():
            manifest = ET.parse(Path(prefix) / entry)
            exported.update(cls.get('name', cls.get('type')) for cls in manifest.findall('.//class'))
    configured = manager['Displays'] + manager['Tools'] + [manager['Views']['Current']]
    assert {item['Class'] for item in configured} <= exported
    plan = next(d for d in manager['Displays'] if d['Class'] == 'moveit_rviz_plugin/Trajectory')
    ompl = yaml.safe_load(resource('athena_moveit_config', 'config/ompl.yaml').read_text())
    assert 'default_planning_response_adapters/DisplayMotionPath' in ompl['response_adapters']
    assert plan['Trajectory Topic'] == ompl['display_path_topic']


def test_description_and_controllers():
    xml = xacro.process_file(str(resource('athena_description','urdf/athena.urdf.xacro'))).toxml()
    root = ET.fromstring(xml)
    links = {n.get('name') for n in root.findall('link')}
    joints = root.findall('joint')
    children = [j.find('child').get('link') for j in joints]
    assert len(children)==len(set(children))
    assert links-set(children)=={'pelvis'}
    parents = {j.find('child').get('link'):j.find('parent').get('link') for j in joints}
    for child in children:
        visited = set()
        while child!='pelvis':
            assert child not in visited
            visited.add(child)
            child = parents[child]
    actuated = {j.get('name'):j for j in joints if j.get('type')=='revolute'}
    inventory = read_config('athena_description','joints.json')
    cfg = yaml.safe_load(resource('athena_description','config/controllers.yaml').read_text())
    ordered = []
    for g,names in inventory.items():
        assert cfg[g+'_controller']['ros__parameters']['joints']==list(names)
        ordered.extend(names)
        for n,values in names.items():
            limits = actuated[n].find('limit')
            assert [float(limits.get(k)) for k in ('lower','upper','effort','velocity')]==values
            assert values[0]<values[1] and min(values[2:])>0
    assert collections.Counter(ordered)==collections.Counter(actuated.keys())
    assert set(ordered)=={j.get('name') for j in root.findall('ros2_control/joint')}
    for m in root.findall('.//visual/geometry/mesh'):
        assert resource('athena_description',m.get('filename').split('athena_description/')[1]).is_file()


def test_reachable_lab_routes_and_obstruction():
    nav = Navigator(read_config('athena_simulation','lab.json'))
    for station in nav.stations.values():
        assert nav.plan(nav.stations['home'],station)
    nav.inflate(nav.dynamic,-.12,-.12,.12,.12)
    assert not nav.plan(nav.stations['home'],nav.stations['pickup'])


def test_harmonic_resolves_contact_collisions(tmp_path):
    model = tmp_path/'athena.urdf'
    model.write_text(xacro.process_file(str(resource('athena_description','urdf/athena.urdf.xacro'))).toxml())
    sdf = ET.fromstring(subprocess.check_output(['gz','sdf','-p',str(model)],text=True))
    count = 0
    for link in sdf.findall('.//model/link'):
        collisions = {c.get('name') for c in link.findall('collision')}
        for sensor in link.findall("sensor[@type='contact']"):
            assert sensor.findtext('contact/collision') in collisions
            count += 1
    assert count==4


def step_sample(gait):
    contacts,clearance = [True,True],[0.,0.]
    if .34 < gait.phase < .73:
        i = 0 if gait.swing==1 else 1
        contacts[i],clearance[i] = False,.024
    return contacts,clearance


def test_contact_gated_stop_and_limits():
    gait = Gait()
    inv = read_config('athena_description','joints.json')['legs']
    for i in range(450):
        contacts,clearance = step_sample(gait)
        q = gait.update(.025,.038 if i<90 else 0.,.05 if i<90 else 0.,contacts,0.,0.,[.03,.03],clearance)
        assert all(lo<=v<=hi for v,(lo,hi,*_) in zip(q,inv.values()))
    assert not gait.active
    assert gait.completed_steps>=2
    gait.update(.025,.03,0,[True,True],0,0,[.03,.03],[0.,0.])
    with pytest.raises(ValueError,match='stance foot'):
        for _ in range(30):
            gait.update(.025,.03,0,[False,False],0,0,[.03,.03],[0.,0.])


@pytest.mark.parametrize('speed,turn',[(.038,0.),(-.038,0.),(0.,.084),(.035,-.08)])
def test_successive_footprints_from_joint_fk(speed,turn):
    model,gait = BodyMass(),Gait()
    inv = read_config('athena_description','joints.json')
    joints = {n:0. for group in inv.values() for n in group}
    theta = turn*gait.period
    dx = speed/turn*math.sin(theta) if turn else speed*gait.period
    dy = speed/turn*(1-math.cos(theta)) if turn else 0.
    for count in range(4):
        side = gait.swing
        for _ in range(100):
            contacts,clearance = step_sample(gait)
            q = gait.update(.025,speed,turn,contacts,0,0,[.03,.03],clearance)
            if gait.completed_steps > count:
                break
        assert gait.completed_steps==count+1
        joints.update(zip(inv['legs'],q))
        _,transforms = model.center(joints)
        swing,stance = ('left','right') if side==1 else ('right','left')
        r,p = transforms[stance+'_ankle_roll_link']
        s,t = transforms[swing+'_ankle_roll_link']
        actual = r.T@(t-p)
        expected = (dx-side*.103*math.sin(theta),dy+side*.103*(1+math.cos(theta)),0.)
        assert actual == pytest.approx(expected,abs=1e-5)
        relative = r.T@s
        assert math.atan2(relative[1,0],relative[0,0])==pytest.approx(theta,abs=1e-6)


@pytest.mark.parametrize('fault,reason',[
    ('stuck','unload'),('low','unload'),('transfer','mass transfer'),('landing','touchdown')])
def test_step_rejects_missing_physical_evidence(fault,reason):
    gait = Gait()
    with pytest.raises(ValueError,match=reason):
        for _ in range(140):
            contacts,clearance = step_sample(gait)
            if fault=='stuck':
                contacts = [True,True]
            if fault=='low':
                clearance = [0.,0.]
            if fault=='landing' and gait.phase>.60:
                contacts[0] = False
            gait.update(.025,.03,0.,contacts,0.,0.,[-.01,-.01] if fault=='transfer' else [.03,.03],clearance)


def test_rotated_support_and_payload_transform():
    strip = convex_hull([(-.12,-.1),(-.1,-.12),(.12,.1),(.1,.12)])
    assert edge_clearance((0.,0.),strip)==pytest.approx(.02/math.sqrt(2))
    assert edge_clearance((-.1,.1),strip)<0
    assert edge_clearance((0.,0.),[])<0
    grasp,goal = Pose(),Pose()
    grasp.position.x,grasp.position.y,grasp.position.z = .05,.01,-.04
    grasp.orientation.x = grasp.orientation.w = math.sqrt(.5)
    goal.position.x,goal.position.y,goal.position.z = .355,-.38,1.072
    goal.orientation.w = 1.
    wrist = wrist_for_payload(goal,grasp)
    assert (wrist.position.x,wrist.position.y,wrist.position.z)==pytest.approx((.305,-.34,1.082))
    assert wrist.orientation.x==pytest.approx(-math.sqrt(.5))


def test_carrier_model_matches_moveit_geometry():
    world = ET.parse(resource('athena_simulation','worlds/laboratory.sdf'))
    carrier = world.find(".//model[@name='sample_carrier']")
    cfg = read_config('athena_simulation','lab.json')['carrier']
    assert np.fromstring(carrier.findtext('link/collision/geometry/box/size'),sep=' ')==pytest.approx(cfg['size'])
    assert float(carrier.findtext('link/inertial/mass'))==pytest.approx(cfg['mass'])
    assert carrier.findtext('plugin/odom_topic')=='/sim/reference/carrier'


def test_support_exchange_and_loss_in_foot_odometry():
    odom = PlantedFeet((-.72,0.))
    offsets = np.array([[0.,.103,-.86],[0.,-.103,-.86]])
    assert odom.update(offsets,[True,False]) is None
    assert odom.update(offsets,[True,True])==pytest.approx((-.72,0.,.86))
    offsets[0] += (.09,0.,.025)
    offsets[1,0] -= .04
    assert odom.update(offsets,[False,True])==pytest.approx((-.68,0.,.86))
    offsets[0,2] -= .025
    assert odom.update(offsets,[True,True])==pytest.approx((-.68,0.,.86))
    offsets[0,0] -= .03
    assert odom.update(offsets,[True,False])==pytest.approx((-.65,0.,.86))
    assert odom.update(offsets,[False,False]) is None
    assert odom.update(offsets,[True,False]) is None
    assert odom.update(offsets,[True,True])==pytest.approx((-.65,0.,.86))


def test_dispatch_boundaries():
    inv = read_config('athena_description','joints.json')
    assert decode('Open your right hand.',inv,{})==[('hand',('right','open'))]
    with pytest.raises(ValueError):
        decode('joint left_elbow_pitch 20',inv,{})
    with pytest.raises(ValueError):
        decode('stride 1 0 12',inv,{})


@pytest.fixture
def supervisor():
    with ExitStack() as cleanup:
        # Reserve a domain separate from the operator's lab and other test runs.
        test_domain = cleanup.enter_context(domain_id())
        if test_domain == int(os.environ.get('ROS_DOMAIN_ID', '0')):
            test_domain = cleanup.enter_context(domain_id())
        rclpy.init(args=[], domain_id=test_domain)
        cleanup.callback(rclpy.try_shutdown)
        node = Supervisor()
        cleanup.callback(node.destroy_node)
        node.outputs = {group: Mock() for group in node.inventory}
        yield node


@pytest.mark.parametrize('damage', ['missing', 'short_vector', 'nan', 'duplicate'])
def test_feedback_fault_holds_last_complete_measurement(supervisor, damage):
    names = [n for group in supervisor.inventory.values() for n in group]
    measured = {n: (i + 1) / 1000 for i, n in enumerate(names)}
    msg = JointState(name=names, position=list(measured.values()))
    supervisor.joints(msg)
    assert 'joints' in supervisor.seen
    if damage == 'missing':
        msg.name.pop()
        msg.position.pop()
    elif damage == 'short_vector':
        msg.position.pop()
    elif damage == 'nan':
        msg.position[0] = math.nan
    else:
        msg.name.append(names[0])
        msg.position.append(.4)
    supervisor.joints(msg)
    assert 'joints' not in supervisor.seen
    supervisor.armed = True
    supervisor.seen.update(dict.fromkeys(('imu', 'odom', 'left', 'right'), supervisor.now()))
    supervisor.tick()
    assert supervisor.fault
    for group, publisher in supervisor.outputs.items():
        publisher.publish.assert_called_once()
        hold = publisher.publish.call_args.args[0]
        assert list(hold.joint_names) == list(supervisor.inventory[group])
        assert list(hold.points[0].positions) == [measured[n] for n in hold.joint_names]


def test_tilt_gates_first_stationary_trajectory(supervisor):
    supervisor.armed = True
    supervisor.margin = .04
    supervisor.begin('head', [('head', [.2, .1])])
    t = supervisor.now()
    supervisor.last_status = t
    supervisor.roll = .20
    supervisor.advance(t, .025, [True, True])
    assert not supervisor.active
    supervisor.outputs['head'].publish.assert_not_called()
    supervisor.roll = 0.
    supervisor.advance(t + .025, .025, [True, True])
    assert supervisor.active
    supervisor.outputs['head'].publish.assert_called_once()


def test_single_support_cannot_start_stride(supervisor):
    supervisor.armed = True
    supervisor.margin = .04
    supervisor.begin('walk', [('stride', (.035, 0., 3.2))])
    t = supervisor.now()
    supervisor.last_status = t
    with pytest.raises(ValueError, match='double support'):
        supervisor.advance(t, .025, [True, False])
    assert not supervisor.gait.active


def set_odom_tf(supervisor, child, stamp_ms, xyz, roll=0.):
    tf = TransformStamped()
    tf.header.frame_id = 'odom'
    tf.child_frame_id = child
    tf.header.stamp = Time(nanoseconds=stamp_ms * 1_000_000).to_msg()
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
    tf.transform.rotation.x = math.sin(roll / 2)
    tf.transform.rotation.w = math.cos(roll / 2)
    supervisor.tf.set_transform(tf, 'contract_test')


def test_camera_observations_survive_tf_lag(supervisor):
    supervisor.now = lambda: 10.125
    for ms in (10000, 10050, 10100):
        sample = supervisor.point((.1, .2, .3), 'camera_optical')
        sample.header.stamp = Time(nanoseconds=ms * 1_000_000).to_msg()
        supervisor.marker('carrier', sample)
    set_odom_tf(supervisor, 'camera_optical', 10050, (1., 0., 0.))
    supervisor.resolve_markers()
    assert supervisor.seen['carrier'] == pytest.approx(10.05)
    assert supervisor.markers['carrier'].point.x == pytest.approx(1.1)
    set_odom_tf(supervisor, 'camera_optical', 10100, (2., 0., 0.))
    supervisor.resolve_markers()
    assert supervisor.seen['carrier'] == pytest.approx(10.1)
    assert supervisor.markers['carrier'].point.x == pytest.approx(2.1)
    supervisor.now = lambda: 11.
    supervisor.marker('guide', sample)
    supervisor.resolve_markers()
    assert 'guide' not in supervisor.markers and not supervisor.pending_markers['guide']


def test_automatic_placement_waits_for_measured_carrier_and_release_ack(supervisor):
    for task in ('pickup', 'deliver', 'assist', 'place'):
        drop = ROUTES[task].index(('reach', 'drop'))
        assert ROUTES[task][drop+1:drop+3] == [('release_at_site', None), ('hand', ('right', 'open'))]
    supervisor.now = lambda: 10.
    supervisor.drop = supervisor.point((.355, 1.82, 1.06), 'odom')
    supervisor.carry_expected = True
    supervisor.latch = Mock()
    supervisor.engaged(Bool(data=True))
    supervisor.start_stage('release_at_site', None, 10.)
    supervisor.now = lambda: 10.2
    supervisor.engaged(Bool(data=True))
    grasp = PoseStamped()
    grasp.header.frame_id = 'right_wrist_pitch_link'
    grasp.header.stamp = Time(nanoseconds=10_100_000_000).to_msg()
    grasp.pose.orientation.w = 1.
    grasp.pose.position.x = .04
    supervisor.payload(grasp)
    def check():
        return supervisor.check_stage('release_at_site', None, supervisor.now())
    assert not check()  # No wrist TF yet.
    for stamp_ms, dx, dz, roll in [(9980, 0., 0., 0.), (10030, -.035, 0., 0.),
                                     (10060, 0., .05, 0.), (10090, 0., -.03, 0.),
                                     (10120, 0., 0., .3)]:
        set_odom_tf(supervisor, grasp.header.frame_id, stamp_ms, (.315+dx, 1.82, 1.072+dz), roll)
        assert not check()
    supervisor.latch.publish.assert_not_called()
    assert supervisor.carry_expected
    set_odom_tf(supervisor, grasp.header.frame_id, 10180, (.315, 1.82, 1.072))
    assert not check()
    supervisor.latch.publish.assert_called_once_with(Bool(data=False))
    assert not check()
    supervisor.latch.publish.assert_called_once()
    supervisor.now = lambda: 10.25
    supervisor.engaged(Bool(data=False))
    assert check()


def test_operator_release_without_drop_site(supervisor):
    assert decode('hand right release', supervisor.inventory, {})[0] == ('latch', False)
    supervisor.latch = Mock()
    supervisor.engaged(Bool(data=True))
    supervisor.start_stage('latch', False, supervisor.now())
    supervisor.latch.publish.assert_called_once_with(Bool(data=False))
