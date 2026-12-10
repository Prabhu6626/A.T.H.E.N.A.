"""Target-side cross-package contracts, including actual Xacro expansion."""
import collections
import subprocess
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from athena_runtime.common import read_config, resource
from athena_runtime.gait import Gait
from athena_runtime.navigation import Navigator
from athena_runtime.tasks import decode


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


def test_contact_gated_stop_and_limits():
    gait = Gait()
    inv = read_config('athena_description','joints.json')['legs']
    for i in range(450):
        q = gait.update(.025,.038 if i<90 else 0.,.05 if i<90 else 0.,[True,True],0.,0.,[.03,.03])
        assert all(lo<=v<=hi for v,(lo,hi,*_) in zip(q,inv.values()))
    assert not gait.active
    gait.update(.025,.03,0,[True,True],0,0,[.03,.03])
    with pytest.raises(ValueError,match='stance foot'):
        for _ in range(30):
            gait.update(.025,.03,0,[False,False],0,0,[.03,.03])


def test_dispatch_boundaries():
    inv = read_config('athena_description','joints.json')
    assert decode('Open your right hand.',inv,{})==[('hand',('right','open'))]
    with pytest.raises(ValueError):
        decode('joint left_elbow_pitch 20',inv,{})
    with pytest.raises(ValueError):
        decode('stride 1 0 12',inv,{})
