"""Lesson 20B Gazebo startup supplement for the frozen runner."""
from pathlib import Path
from time import monotonic

import backends
import benchmark
from store import digest, load, write


class ReadyGazebo(benchmark.Gazebo):
    def start(self):
        # Retain the original partition, pause handshake and aligned initial sample.
        initial = super().start()
        metadata = self.root / "backend.json"
        write(metadata, dict(load(metadata), readiness_sha256=digest(Path(__file__))))
        self.check_commands()
        return initial

    def check_commands(self):
        # ROS discovery does not establish delivery to our Gazebo Transport
        # subscribers. Only probe while paused, before the first policy command.
        clock = self.clock
        self.echo.clear()
        expected = dict.fromkeys(self.pub, (0., 0., 0.))
        retry_at = 0.
        attempts = 0

        def ready():
            nonlocal retry_at, attempts
            if self.clock != clock or any(p.poll() is not None for p in self.procs):
                raise RuntimeError("Gazebo advanced or exited during command readiness")
            received = self.echo.copy()
            if any(expected.get(n) != value for n, value in received.items()):
                raise RuntimeError(f"Unexpected startup command echo: {received}")
            if received == expected:
                return True
            now = monotonic()
            if now >= retry_at:
                attempts += 1
                retry_at = now + .25
                for name, pub in self.pub.items():
                    if name not in received and pub.get_subscription_count():
                        pub.publish(backends.Twist())
            return False

        try:
            self.wait(ready, "command bridge readiness", timeout=10)
        finally:
            self.log(f"command readiness clock={self.clock} rounds={attempts} "
                     f"missing={sorted(expected.keys() - self.echo.keys())} "
                     f"echo={self.echo.copy()} processes={self.process_status()}")
        self.echo.clear()


if __name__ == "__main__":
    benchmark.Gazebo = ReadyGazebo
    benchmark.main()
