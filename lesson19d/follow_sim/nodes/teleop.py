#!/usr/bin/python3
"""One target driver for Gazebo and terminal key presses."""
import os
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int32

from common import SimNode, Twist, twist


KEYS = {'1': (.4, 1.15), '2': (.4, -1.15), 'w': (.4, 0), 'a': (0, 1.15), 'd': (0, -1.15), 's': (0, 0), ' ': (0, 0)}


class Keyboard(SimNode):
    def __init__(self, fd):
        super().__init__('target_keyboard')
        self.fd = fd
        self.pub = self.create_publisher(Twist, '/target/cmd_vel', 1)
        self.create_subscription(Int32, '/target/keypress', self.gui_key, 1)
        self.deadline = self.last_time = self.advanced = 0.
        self.command = (0, 0)
        self.running = True
        self.status = None
        self.create_timer(.03, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def gui_key(self, msg):
        if 0 <= msg.data < 128:
            self.press(chr(msg.data).lower())

    def press(self, key):
        if key in KEYS:
            self.command = KEYS[key]
            self.deadline = time.monotonic() + .35

    def update(self):
        if self.fd is not None:
            while select.select([self.fd], [], [], 0)[0]:
                key = os.read(self.fd, 1)
                if key in (b'', b'q', b'Q', b'\x1b'):
                    self.running = False
                    return
                if key.lower() in (b"w", b"a", b"d", b"s", b" "):
                    self.press(key.decode(errors='ignore').lower())
        wall, sim = time.monotonic(), self.now()
        if sim < self.last_time:
            self.deadline = 0.
        if sim > self.last_time:
            self.advanced = wall
        self.last_time = sim
        paused = sim <= 0 or wall - self.advanced > .35
        if paused:
            self.deadline = 0.
        v, w = self.command if wall < self.deadline else (0, 0)
        self.pub.publish(twist(v, w))
        if paused:
            status = 'Waiting for simulation time. Press Play in Gazebo.'
        elif not self.pub.get_subscription_count():
            status = 'Waiting for the target command bridge.'
        elif v or w:
            status = f'v={v:.2f} m/s, turn={w:.2f} rad/s'
        else:
            status = 'Stopped. Hold W in Gazebo or the launch terminal. A/D turn, S stops.'
        if status != self.status:
            if self.fd is not None:
                print('Target | ' + status, flush=True)
            self.status = status


def main():
    fd = sys.stdin.fileno() if '--gui-only' not in sys.argv and sys.stdin.isatty() else None
    old = termios.tcgetattr(fd) if fd is not None else None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Keyboard(fd)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        if fd is not None:
            tty.setcbreak(fd)
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        if fd is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        for _ in range(3):
            node.pub.publish(Twist())
            time.sleep(.03)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
