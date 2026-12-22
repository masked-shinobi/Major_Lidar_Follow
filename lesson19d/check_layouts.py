"""Inspect the installed layout pool and target cameras without starting Gazebo."""
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(os.environ['FOLLOW_WS'])/'install/follow_sim/share/follow_sim'
model = ET.parse(root/'models/target/model.sdf')
cameras = model.findall('.//sensor[@type="camera"]')
assert {s.findtext('topic') for s in cameras} == {'/target/front','/target/rear'}
for camera in cameras:
    assert camera.findtext('camera/image/width') == '320'
    assert camera.findtext('camera/image/height') == '180'
    assert camera.findtext('update_rate') == '8'

pool = None
for name in ('demo','moving','multiple','occlusion','empty','single','narrow'):
    layout = json.loads((root/'config'/f'{name}.json').read_text())
    models = ET.parse(root/'worlds'/f'{name}.sdf').findall('world/model')
    disks = {m.get('name'): m for m in models if m.get('name').startswith('disk')}
    active = []
    slots = []
    assert len(disks) == len(layout['positions'])
    for i,xyz in enumerate(layout['positions']):
        disk = disks[f'disk{i}']
        assert list(map(float,disk.findtext('pose').split()[:3])) == xyz
        radius = float(disk.findtext('link/collision/geometry/cylinder/radius'))
        moving = disk.findtext('static') != 'true'
        slots.append((radius,moving))
        if xyz[2] > 0:
            active.append((xyz[:2],radius,moving))
        else:
            assert xyz[2] < -1 and xyz[1] < -10
    assert sorted(active) == sorted((o['xy'],o['radius'],o['moving']) for o in layout['objects'])
    if pool is not None:
        assert slots == pool
    pool = slots
    print(name,len(active),'active disks')
