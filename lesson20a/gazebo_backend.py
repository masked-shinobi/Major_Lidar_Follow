"""Gazebo startup and process ownership for the Lesson 20A development run."""

import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4

import backends


CONTROL = "/world/arena/control"


class Gazebo(backends.Gazebo):
    def start(self):
        self.partition = f"lesson20a_{uuid4().hex}"
        previous_partition = backends.PARTITION
        previous_env = os.environ.get("GZ_PARTITION")
        (self.root / "backend.json").write_text(
            json.dumps({
                "partition": self.partition,
                "gazebo_backend_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            }, indent=2)
        )
        backends.PARTITION = self.partition
        try:
            return super().start()
        finally:
            backends.PARTITION = previous_partition
            if previous_env is None:
                os.environ.pop("GZ_PARTITION", None)
            else:
                os.environ["GZ_PARTITION"] = previous_env

    def launch(self, *args):
        if args[:2] == ("gz", "sim"):
            args = (*args[:2], "-v", "3", *args[2:])
        super().launch(*args)
        self.log(f"started pid={self.procs[-1].pid} partition={self.partition} {args[0]}")

    def log(self, message):
        with (self.root / "server.log").open("a") as log:
            print(f"[lesson20a {time.time():.3f}] {message}", file=log)

    def service_ready(self):
        if CONTROL not in self.transport.service_list():
            return False
        # The server starts paused. Reassert pause without asking for any steps.
        # Only this request is safe to repeat if its acknowledgement is lost.
        ok, response = self.transport.request(
            CONTROL, backends.WorldControl(pause=True),
            backends.WorldControl, backends.Boolean, 500,
        )
        return ok and response.data

    def step(self):
        if self.tick == 0:
            start = time.monotonic()
            try:
                self.wait(self.service_ready, "Gazebo control service readiness", timeout=30)
            except TimeoutError:
                self.log(f"control readiness failed processes={self.process_status()}")
                raise
            self.log(f"control ready after {time.monotonic() - start:.3f}s clock={self.clock}")
        try:
            # Keep the historical step size and clock checks. A failed response
            # can follow an accepted step, so never resend a multi-step request.
            super().step()
        except Exception as exc:
            self.log(f"step failed tick={self.tick} clock={self.clock} "
                     f"processes={self.process_status()} error={exc}")
            raise

    def process_status(self):
        return [(process.pid, process.poll()) for process in self.procs]

    def close(self):
        # Signal owned groups even if a launcher (the group leader) already exited.
        try:
            for process in self.procs:
                signal_group(process.pid, signal.SIGINT)
            deadline = time.monotonic() + 4
            for process in self.procs:
                try:
                    process.wait(max(0, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass
            for process in self.procs:
                if signal_group(process.pid, signal.SIGKILL):
                    self.log(f"forced cleanup of group {process.pid}")
            for process in self.procs:
                process.wait()
            if self.procs:
                self.log(f"closed processes={self.process_status()}")
        finally:
            # Dropping the transport node also releases its command subscriptions.
            self.transport = None
            if self.node is not None:
                self.node.destroy_node()
            if backends.rclpy.ok():
                backends.rclpy.shutdown()


def signal_group(pid, sig):
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        return False
    return True
