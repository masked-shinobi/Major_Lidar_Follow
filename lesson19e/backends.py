import sys
import os, signal, subprocess, time
from copy import deepcopy
from collections import defaultdict

import numpy as np
import yaml
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from ros_gz_interfaces.msg import Contacts
from gz.transport13 import Node

sys.path.append("/usr/lib/python3/dist-packages")
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.twist_pb2 import Twist as GzTwist

sys.path.pop()
import generate as g
from detector import stamp
from adapter import measure, ranges
from common import twist, Twist
from apps.interactive_robot_sim import simulation as sim
from apps.interactive_robot_sim.worlds import scene, disk, LAYOUTS


PARTITION = f"lesson19e_{time.time_ns()}"


def scenarios():
    for kind in ["empty", "single", "multiple", "dynamic", "varied", "occlusion"]:
        for i in range(5):
            d = (i - 2) * 0.16
            objects = {
                "single": [disk(5.85 + d, 5.58 + d / 2, 0.4)],
                "multiple": [disk(3, 4 + d), disk(5.4, 5.65 + d), disk(7.1, 4.24 + d)],
                "dynamic": [disk(5.9 + d, 3.2, vy=0.19), disk(7.6, 7.35 + d, vy=-0.16)],
                "occlusion": [disk(5.5 + d, 5.87), disk(6.8, 4.15 + d)],
            }.get(kind, [])
            name = f"Lesson 19E {kind}-{i}"
            LAYOUTS[name] = objects
            s = scene(name)
            commands = []
            for k in range(150):
                v, w = 0.22 + i * 0.024, (0.12 + d * 0.16) * [1, -1, -1, 1, 0][k // 30]
                if kind == "varied":
                    v, w = [
                        (v, 0),
                        (0, 0.55 + d),
                        (0.39, 0),
                        (0.16, -0.72),
                        (0.34, 0.16),
                    ][k // 30]
                commands.append([v, w])
            yield dict(
                id=f"{kind}-{i}",
                layout=s,
                commands=commands,
                windows=[[31 + i * 4, 51 + i * 5]] if kind == "occlusion" else [],
            )


class IR:
    def __init__(self, folder, s):
        self.layout = s["layout"]
        self.objects = self.layout["objects"]
        self.world = None

    def start(self):
        self.world = sim.Simulation(self.layout, "Classical V4")
        self.objects = self.world.input.objects
        raw, info = self.world.env.task.reset(seed=self.layout["seed"])
        return self.sample(raw, info)

    def sample(self, raw, info):
        return (
            info["follower_state"],
            info["target_state"],
            raw[:46],
            dict(f_contact=info["collision"], t_contact=info["target_collision"]),
        )

    def advance(self, p, v, w, cmd):
        self.world.input.command = cmd
        raw, _, term, trunc, info = self.world.env.task.step(p.previous)
        f, t, x, a = self.sample(raw, info)
        return f, t, x, dict(a, terminated=term or trunc)

    def close(self):
        if self.world:
            self.world.close()


def pose(m):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return np.array(
        [
            p.x,
            p.y,
            np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
        ]
    )


class Gazebo:
    def __init__(self, folder, s):
        self.root = folder
        self.layout = deepcopy(s["layout"])
        self.objects = self.layout["objects"]
        self.mobile = {f"disk{i}": o for i, o in enumerate(self.objects) if o["moving"]}
        self.procs = []
        self.odom = defaultdict(list)
        self.contacts = []
        self.scans = []
        self.clock = 0
        self.tick = 0
        self.node = None

    def launch(self, *args):
        with (self.root / "server.log").open("a") as log:
            self.procs.append(
                subprocess.Popen(args, stdout=log, stderr=log, start_new_session=True)
            )

    def wait(self, test, reason, timeout=10):
        end = time.monotonic() + timeout
        while not test():
            if time.monotonic() > end or any(p.poll() != None for p in self.procs):
                raise TimeoutError(
                    f"{reason}, clock={self.clock}, scans={len(self.scans)}, odom={[(n, len(m)) for n, m in self.odom.items()]}"
                )
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def start(self):
        g.ROOT = self.root
        for sub in ("worlds", "config"):
            (self.root / sub).mkdir()
        g.generate("trial", self.layout)
        # Echo commands through Gazebo transport, independent of wheel response.
        config = self.root / "config/trial.yaml"
        routes = yaml.safe_load(config.read_text())
        self.echo = {}
        self.wheels = []
        routes.append(
            dict(
                direction="GZ_TO_ROS",
                gz_topic_name="/model/follower/odometry",
                ros_topic_name="/wheel",
                gz_type_name="gz.msgs.Odometry",
                ros_type_name="nav_msgs/msg/Odometry",
            )
        )
        config.write_text(yaml.safe_dump(routes))
        os.environ["GZ_PARTITION"] = PARTITION
        self.transport = Node()
        rclpy.init()
        self.node = rclpy.create_node("paired_evaluation")
        sub = self.node.create_subscription
        sub(
            Clock,
            "/clock",
            lambda m: setattr(self, "clock", m.clock.sec + m.clock.nanosec * 1e-9),
            qos_profile_sensor_data,
        )
        sub(LaserScan, "/follower/scan", self.scans.append, qos_profile_sensor_data)
        sub(Odometry, "/wheel", self.wheels.append, qos_profile_sensor_data)
        self.pub = {}
        for n in ["follower", "target", *self.mobile]:
            self.transport.subscribe(
                GzTwist,
                f"/{n}/cmd_vel",
                lambda m, name=n: self.echo.update(
                    {name: (m.linear.x, m.linear.y, m.angular.z)}
                ),
            )
            self.pub[n] = self.node.create_publisher(Twist, f"/{n}/cmd_vel", 10)
            sub(Odometry, f"/{n}/odom", self.odom[n].append, qos_profile_sensor_data)
            if n not in self.mobile:
                sub(
                    Contacts,
                    f"/{n}/contacts",
                    lambda m, key=n: (
                        self.contacts.append(
                            [
                                key,
                                stamp(m),
                                [
                                    [c.collision1.name, c.collision2.name]
                                    for c in m.contacts
                                ],
                            ]
                        )
                        if m.contacts
                        else None
                    ),
                    qos_profile_sensor_data,
                )
        self.launch(
            "gz",
            "sim",
            "-s",
            "--headless-rendering",
            str(self.root / "worlds/trial.sdf"),
        )
        self.launch(
            "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
            "--ros-args",
            "-p",
            f"config_file:={self.root}/config/trial.yaml",
        )
        self.wait(
            lambda: all(p.get_subscription_count() for p in self.pub.values()),
            "bridge discovery",
        )
        time.sleep(1)
        for i in range(8):
            self.step()
            if (
                self.scans
                and all(self.odom.values())
                and abs(stamp(self.scans[-1]) - self.clock) < 0.011
            ):
                return self.sample()
        raise RuntimeError("missing startup scan/odom")

    def step(self):
        goal = (self.tick + 1) * 0.1
        ok, res = self.transport.request(
            "/world/arena/control",
            WorldControl(pause=True, multi_step=20),
            WorldControl,
            Boolean,
            5000,
        )
        if not ok or not res.data:
            raise RuntimeError("step service failed")
        self.wait(lambda: self.clock >= goal - 1e-6, "missing clock")
        self.tick += 1
        if abs(self.clock - goal) > 1e-6:
            raise RuntimeError("clock drift")
        for _ in range(40):
            rclpy.spin_once(self.node, timeout_sec=0.0002)

    def sample(self):
        self.wait(
            lambda: self.scans and stamp(self.scans[-1]) >= self.clock - 0.011,
            "missing scan",
            1,
        )
        scan = self.scans[-1]
        ts = stamp(scan)
        self.wait(
            lambda: all(
                ms and stamp(ms[-1]) >= ts - 0.022 for ms in self.odom.values()
            ),
            "missing odometry",
            1,
        )
        nearest = {
            n: min(ms, key=lambda m: abs(stamp(m) - ts)) for n, ms in self.odom.items()
        }
        skew = max(abs(stamp(m) - ts) for m in nearest.values())
        if skew > 0.022:
            raise RuntimeError("odometry skew")
        for n, obj in self.mobile.items():
            obj["xy"] = pose(nearest[n])[:2].tolist()
        a = dict(
            clock=self.clock,
            scan_time=ts,
            delay=self.clock - ts,
            skew=skew,
            contacts=self.contacts,
            f_contact=any(c[0] == "follower" for c in self.contacts),
            t_contact=any(c[0] == "target" for c in self.contacts),
            odom_counts={n: len(ms) for n, ms in self.odom.items()},
            scan_count=len(self.scans),
        )
        if self.wheels:
            wheel = min(self.wheels, key=lambda m: abs(stamp(m) - ts))
            a.update(wheel=pose(wheel), wheel_stamp=stamp(wheel))
            self.wheels.clear()
        self.contacts = []
        for ms in self.odom.values():
            ms.clear()
        self.scans.clear()
        return pose(nearest["follower"]), pose(nearest["target"]), ranges(scan), a

    def advance(self, p, v, w, cmd):
        self.echo.clear()
        sent = {}
        start = time.monotonic()
        for n, pub in self.pub.items():
            if not pub.get_subscription_count():
                raise RuntimeError("command bridge lost " + n)
            if n in self.mobile:
                m = Twist()
                m.linear.y = self.mobile[n]["velocity"][1]
            else:
                m = twist(v, w) if n == "follower" else twist(*cmd)
            sent[n] = (m.linear.x, m.linear.y, m.angular.z)
            pub.publish(m)
        self.wait(lambda: self.echo == sent, "missing or different command echo", 1)
        latency = time.monotonic() - start
        time.sleep(0.005)
        self.step()
        f, t, x, a = self.sample()
        return f, t, x, dict(a, echo_wall_s=latency)

    def close(self):
        for p in self.procs:
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in self.procs:
            try:
                p.wait(4)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        if hasattr(self, "transport"):
            for n in getattr(self, "pub", {}):
                self.transport.unsubscribe(f"/{n}/cmd_vel")
        if self.node:
            self.node.destroy_node()
            rclpy.shutdown()
