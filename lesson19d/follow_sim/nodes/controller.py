"""Only subscriber input besides /clock is the simulated detector packet."""
import json
import time
import numpy as np
from std_msgs.msg import Bool
from rclpy.clock import Clock,ClockType
from apps.interactive_robot_sim.simulation import checkpoint,load_model,decode_action
from src.environments.moving_target_following_env import DISTANCE_SCALE
from src.environments.occlusion_safety_v4 import Guarded
from src.environments.occlusion_safety_v5 import Reserve
from common import SimNode,String,Twist,twist,packet,run


class Policy:
    def __init__(self,mode,seed):
        self.mode,self.seed = mode,seed
        self.model = None
        if mode.startswith('hybrid'):
            path,self.digest = checkpoint(seed)
            self.model = load_model(path,seed,self.digest)
        self.reset()

    def reset(self):
        predict = self.predict if self.model else None
        self.control = Reserve(predict) if self.mode.endswith('5') else Guarded(predict,'search')
        self.previous = np.array([-1.,0.],np.float32)

    def predict(self,x):
        if not self.model.observation_space.contains(x):
            raise ValueError('Invalid SAC input')
        start = time.perf_counter()
        a = self.model.predict(x,deterministic=True)[0]
        self.inference_ms = (time.perf_counter()-start)*1000
        if not self.model.action_space.contains(a):
            raise ValueError('Invalid SAC output')
        return a

    def step(self,frame,visible):
        x = np.asarray(frame,dtype=np.float32)
        if (x.shape!=(46,) or not np.all(np.abs(x)<=1) or (x[:36]<.05/6-1e-7).any()
                or x[40]<0 or (x[42:]<0).any() or type(visible)!=bool or (not visible and x[36:40].any())):
            raise ValueError('Invalid detector frame')
        self.inference_ms = None
        self.control.observe(np.concatenate([x,self.previous]),visible)
        sent,data = self.control.command()
        # Archived V4 uses NaN for a restart guard that was not evaluated.
        if np.isnan(data['restart_slack']):
            data['restart_slack'] = None
        v,w = decode_action(sent).ravel()
        self.previous = sent.copy()
        return v,w,dict(data,inference_ms=self.inference_ms,visible=visible,controller=self.mode,
                        seed=self.seed if self.model else None,v=v,w=w)


class Controller(SimNode):
    def __init__(self):
        super().__init__('autonomous_follower')
        self.policy = Policy(self.declare_parameter('mode','hybrid_v5').value,
                             self.declare_parameter('seed',51000101).value)
        self.drive = self.create_publisher(Twist,'/follower/cmd_vel',1)
        self.status = self.create_publisher(Bool,'/follower/intervention',5)
        self.log = self.create_publisher(String,'/follower/telemetry',10)
        self.last = None
        self.wall = 0
        self.create_subscription(String,'/target/measurement',self.receive,1)
        self.create_timer(.04,self.watch,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Ready {self.policy.mode} {getattr(self.policy,"digest","classical")}')

    def stop(self,reason='shutdown'):
        self.drive.publish(Twist())
        if self.last is not None or reason!='timeout':
            self.log.publish(packet(time=self.now(),stop=reason,v=0,w=0))
            self.status.publish(Bool())
            self.policy.reset()
        self.last = None

    def watch(self):
        if (self.last is None or not -.05<=self.now()-self.last<=.20
                or time.monotonic()-self.wall>.75):
            self.stop('timeout')

    def receive(self,m):
        try:
            d = json.loads(m.data)
            t = d['time']
            if self.now()<=0 or not -.05<=self.now()-t<=.15:
                return self.stop('stale')
            if self.last is not None and not .09<=t-self.last<=.11:
                self.stop('discontinuity')
                return
            v,w,data = self.policy.step(d['frame'],d['visible'])
            distance = np.linalg.norm(d['frame'][36:38])*DISTANCE_SCALE if d['visible'] else None
            telemetry = packet(time=t,distance_m=distance,**data)
            self.last,self.wall = t,time.monotonic()
            self.drive.publish(twist(v,w))
            self.status.publish(Bool(data=bool(data['intervention'])))
            self.log.publish(telemetry)
        except Exception as e:
            self.stop(str(e))
            self.get_logger().error(str(e),throttle_duration_sec=2.)


if __name__=='__main__':
    run(Controller)
