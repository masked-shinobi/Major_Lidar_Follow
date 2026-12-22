import json
import signal
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import String


def twist(v=0.,w=0.):
    m = Twist()
    m.linear.x, m.angular.z = float(v),float(w)
    return m


def packet(**data):
    return String(data=json.dumps(data,allow_nan=False,default=lambda v:v.item()))


class SimNode(Node):
    def now(self):
        return self.get_clock().now().nanoseconds/1e9


def run(cls):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = cls()
    quitting = False

    def request_exit(*_):
        nonlocal quitting
        quitting = True

    signal.signal(signal.SIGINT,request_exit)
    signal.signal(signal.SIGTERM,request_exit)
    try:
        while not quitting:
            rclpy.spin_once(node,timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
