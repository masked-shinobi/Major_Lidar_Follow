"""Short live ROS test. Run from a sourced workspace with no other demo running."""
import collections
import json
import os
from pathlib import Path
import pty
import signal
import statistics
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool,String
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data as qos

world,mode = sys.argv[1:3]
ws = Path(os.environ['FOLLOW_WS'])
os.chdir(ws)
os.environ.update(ROS_DOMAIN_ID='79',GZ_PARTITION='lesson19d_'+str(os.getpid()))
out = ws/'smoke'/f'{world}_{mode}_{time.time_ns()}'
out.mkdir(parents=True)
print(out,flush=True)
rclpy.init()
node = rclpy.create_node('lesson19d_probe')
trace = (out/'events.jsonl').open('w')
seen = collections.Counter()
rows,contacts,positions,commands,frames = [],[],{},[],set()
start = time.monotonic()


def record(name,msg):
    seen[name]+=1
    if name in ('/follower/telemetry','/evaluation/contacts'):
        data = json.loads(msg.data)
        (contacts if 'contacts' in name else rows).append(data)
        print(json.dumps(data),file=trace,flush=True)
    if isinstance(msg,Odometry):
        p = msg.pose.pose.position
        positions.setdefault(name,[]).append((p.x,p.y))
    if isinstance(msg,TFMessage):
        frames.update(tf.child_frame_id for tf in msg.transforms)
    if isinstance(msg,LaserScan) and seen[name]==1:
        print('First scan',msg.header.frame_id,list(msg.ranges),flush=True)
    if name=='/target/cmd_vel':
        commands.append((msg.linear.x,msg.angular.z))


for key,typ in {'/clock':Clock,'/follower/scan':LaserScan,'/tf':TFMessage,
        '/target/odom':Odometry,'/follower/odom':Odometry,'/follower/cmd_vel':Twist,
        '/target/cmd_vel':Twist,'/target/measurement':String,'/follower/intervention':Bool,
        '/evaluation/contacts':String,'/follower/telemetry':String,'/disk0/odom':Odometry,'/disk1/odom':Odometry}.items():
    node.create_subscription(typ,key,lambda m,n=key:record(n,m),qos)


def spin(seconds,until=lambda:False,key=None):
    end = time.monotonic()+seconds
    repeat = 0
    while time.monotonic()<end and not until():
        if key and time.monotonic()>repeat:
            os.write(master,key)
            repeat = time.monotonic()+.08
        rclpy.spin_once(node,timeout_sec=.025)


def control(request):
    result = subprocess.check_output(['gz','service','-s','/world/arena/control',
        '--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean',
        '--timeout','6000','--req',request],text=True)
    assert 'true' in result,result


master,slave = pty.openpty()
launch = subprocess.Popen(['ros2','launch','follow_sim','demo.launch.py','external_keyboard:=true','gui:='+os.getenv('SMOKE_GUI','false'),'paused:=true',
                           'world:='+world,'mode:='+mode],stdout=(out/'launch.log').open('w'),
                          stderr=subprocess.STDOUT,start_new_session=True)
keyboard = subprocess.Popen(['python3','install/follow_sim/lib/follow_sim/teleop.py',
                             '--ros-args','-p','use_sim_time:=true'],stdin=slave,start_new_session=True)
try:
    spin(45,lambda:node.count_publishers('/follower/telemetry') and
         node.count_publishers('/target/measurement') and node.count_publishers('/follower/scan')
         or launch.poll()!=None)
    assert launch.poll()==None
    # Publisher discovery can precede clock subscription and sensor readiness.
    spin(10,lambda:seen['/clock'] and node.count_subscribers('/clock')>=3)
    assert seen['/clock'] and node.count_subscribers('/clock')>=3
    spin(1.)
    control('pause: false')
    spin(35,lambda:sum('state' in r for r in rows)>=2 or launch.poll()!=None)
    assert rows and launch.poll()==None, 'No controller telemetry'
    begin = time.monotonic(),rows[-1]["time"]
    spin(1.3,key=b'w')
    spin(.6)
    assert commands[-1]==(0,0), 'Key timeout'
    for key in (b'a',b'd',b's',b' '):
        spin(.24,key=key)
    os.write(master,b'q')
    spin(30,lambda:bool(rows) and rows[-1]['time']>=max(6,rows[0]['time']+4))
    print("RTF",(rows[-1]["time"]-begin[1])/(time.monotonic()-begin[0]))
    assert keyboard.poll()==0 and commands[-1]==(0,0)
    assert node.count_publishers('/follower/cmd_vel')==1
    assert all(seen[k] for k in ['/clock','/target/measurement','/follower/intervention','/follower/scan'])
    assert {'target/base_link','follower/base_link'}<=frames
    assert {(0.,1.15),(0.,-1.15),(.4,0.)}<=set(commands)
    for n in ['follower','target']:
        path = positions[f'/{n}/odom']
        assert max(x for x,y in path)-min(x for x,y in path)>.05,n
    if world in ('moving','demo'):
        for disk,sign in [('disk0',1),('disk1',-1)]:
            path = positions[f'/{disk}/odom']
            assert sign*(path[-1][1]-path[0][1])>.1,disk
    valid = [r for r in rows if 'state' in r]
    assert len(valid)>=10
    assert not [r for r in rows if "stop" in r], "Unexpected fail-safe stop"
    assert any(r['inference_ms']!=None for r in valid)==mode.startswith('hybrid')
    if world=='occlusion':
        assert any(r['recovery'] for r in valid) and not valid[-1]['recovery']
    if world in ('multiple','empty'):
        control('pause: true')
        spin(.95)
        assert rows[-1].get('stop')=='timeout'
        control('reset: {all: true}')
        spin(.4)
        control('pause: false')
        spin(12,lambda:len(rows)>2 and all('state' in r and r['time']<2 for r in rows[-2:]))
        assert 'state' in rows[-1] and rows[-1]['time']<2, 'No control after reset'
        print('Reset verified',rows[-1]['time'])
finally:
    if keyboard.poll()==None:
        keyboard.terminate()
    if launch.poll()==None:
        launch.send_signal(signal.SIGINT)
        try:
            launch.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid,signal.SIGTERM)
    print('topics',seen,'TF',frames,'contacts',len(contacts))
    print('motion',{k:(v[0],v[-1]) for k,v in positions.items()})
    print('states',collections.Counter(r.get('state',r.get('stop')) for r in rows),
          'interventions',sum(bool(r.get('intervention')) for r in rows))
    for key in ['inference_ms','control_us','filter_us']:
        values = [r[key] for r in rows if r.get(key)!=None]
        if values:
            print(key,'median',statistics.median(values),'max',max(values))
    if rows:
        print('sim stamps',rows[0]['time'],rows[-1]['time'])
    node.destroy_node()
    rclpy.shutdown()
