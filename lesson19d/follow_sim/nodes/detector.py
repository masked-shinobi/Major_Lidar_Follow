"""Privileged simulation node. Pair each laser scan with nearby world odometry."""
from collections import deque
import json
import math
from pathlib import Path
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ros_gz_interfaces.msg import Contacts
from rclpy.qos import qos_profile_sensor_data as sensor
from adapter import measure,ranges
from common import SimNode,String,Twist,twist,packet,run


def stamp(m):
    t = m.header.stamp
    return t.sec+t.nanosec*1e-9


class Detector(SimNode):
    def __init__(self):
        super().__init__('simulated_detector')
        path = Path(self.declare_parameter('layout','').value)
        self.scenes = {p.stem:json.loads(p.read_text()) for p in path.parent.glob('*.json')}
        self.current = path.stem
        self.create_subscription(String,'/arena/selection',self.select,1)
        self.frames = self.create_publisher(String,'/target/measurement',1)
        self.events = self.create_publisher(String,'/evaluation/contacts',10)
        self.drives = {f'disk{i}':self.create_publisher(Twist,f'/disk{i}/cmd_vel',1)
                       for i in range(2)}
        self.reset()
        for name in ('follower','target',*self.drives):
            self.create_subscription(Odometry,f'/{name}/odom',lambda m,n=name:self.pose(n,m),sensor)
            if name not in self.drives:
                self.create_subscription(Contacts,f'/{name}/contacts',lambda m,n=name:self.contacts(n,m),sensor)
        self.create_subscription(LaserScan,'/follower/scan',self.scan,sensor)

    def select(self,msg):
        if msg.data in self.scenes and msg.data != self.current:
            self.stop()
            self.current = msg.data
            self.reset()

    def reset(self):
        from copy import deepcopy
        self.scene = deepcopy(self.scenes[self.current])
        self.active = {f'disk{i}':obj for i,obj in enumerate(self.scene['objects']) if obj['moving']}
        self.poses = {}
        self.pending = self.previous = self.last = None


    def contacts(self,n,m):
        if m.contacts:
            self.events.publish(packet(time=stamp(m),robot=n,
                pairs=[[c.collision1.name,c.collision2.name] for c in m.contacts]))

    def pose(self,n,m):
        if n in self.drives and n not in self.active:
            return
        t = stamp(m)
        if n in self.poses and t < self.poses[n][-1][0]-.1:
            self.reset()
        p,q = m.pose.pose.position,m.pose.pose.orientation
        if not math.isclose(sum(a*a for a in [q.x,q.y,q.z,q.w]),1,abs_tol=.001) or not all(
                math.isfinite(a) for a in (p.x,p.y)):
            self.poses.pop(n,None)
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        self.poses.setdefault(n,deque(maxlen=15)).append((t,np.array([p.x,p.y,yaw])))
        if n in self.drives:
            pub,obj = self.drives[n],self.active[n]
            v = obj['velocity'][1]
            if (p.y > 9.62 and v>0) or (p.y < .38 and v<0):
                v = obj['velocity'][1] = -v
            cmd = Twist()
            cmd.linear.y = v
            pub.publish(cmd)
        self.flush()

    def scan(self,m):
        if self.last is not None and stamp(m)<self.last-.1:
            self.reset()
        self.pending = m
        self.flush()

    def flush(self):
        if self.pending is None or len(self.poses)!=2+len(self.active):
            return
        t = stamp(self.pending)
        if any(hist[-1][0]<t-1e-6 for hist in self.poses.values()):
            return
        m,self.pending = self.pending,None
        if self.last is not None and abs(t-self.last-.1)>.01:
            self.previous = None
        closest = {n:min(hist,key=lambda sample:abs(sample[0]-t)) for n,hist in self.poses.items()}
        if any(abs(ts-t)>.022 for ts,_ in closest.values()):
            return
        for n,obj in self.active.items():
            obj['xy'] = closest[n][1][:2]
        f,b = [closest[n][1] for n in ('follower','target')]
        blackout = any(lo<=round(t*10)<hi for lo,hi in self.scene['windows'])
        try:
            frame,visible = measure(ranges(m),f,b,self.previous,self.scene['objects'],blackout)
            self.frames.publish(packet(time=t,visible=visible,frame=frame.tolist()))
            self.previous,self.last = (f,b),t
        except ValueError as e:
            self.frames.publish(packet(time=t,error=str(e)))
            self.get_logger().error(str(e),throttle_duration_sec=2.)

    def stop(self):
        for pub in self.drives.values():
            pub.publish(Twist())


if __name__=='__main__':
    run(Detector)
