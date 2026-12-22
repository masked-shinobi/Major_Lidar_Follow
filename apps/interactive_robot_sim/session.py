"""Session state and fixed-step clock, independent of the rendering rate."""

from collections import deque
from time import perf_counter

from .keyboard import Keyboard
from .recording import Recorder, SESSIONS
from .simulation import CONTROLLERS, DEFAULT_CONTROLLER, DEFAULT_SEED, DT, SEEDS, Simulation
from .worlds import CUSTOM, Editor, LAYOUTS, scene


class Session:
    def __init__(self, scenario="Multiple static obstacles", controller=DEFAULT_CONTROLLER,
                 seed=DEFAULT_SEED, replay=None, folder=SESSIONS):
        self.folder = folder
        self.keys = Keyboard()
        self.layers = dict.fromkeys(("LiDAR", "Band", "Trails", "Estimate", "Headings"), True)
        self.layers["Truth"] = False
        self.custom = []
        self.recording = False
        self.writer = self.editor = None
        self.replay = replay
        layout = replay.layout if replay else scene(scenario)
        self.sim = Simulation(layout, controller, seed)
        self._ready()

    def _ready(self):
        self.keys.clear()
        self.editor = None
        self.status = "Ready"
        self.message = ""
        self.previous_start = self.due = None
        self.missed = 0
        self.follower_trail = deque(maxlen=1500)
        self.target_trail = deque(maxlen=1500)
        self.measured_trail = deque(maxlen=1500)
        self._append_positions()

    def _append_positions(self):
        row = self.sim.row
        self.follower_trail.append(row["follower"][:2])
        self.target_trail.append(row["target"][:2])
        self.measured_trail.append(row["target"][:2] if row["visible"] else None)

    def _finish(self, reason):
        if self.writer:
            writer, self.writer = self.writer, None
            writer.finish(self.sim.row, reason)
            print("Exported session", writer.folder, flush=True)

    def close(self):
        try:
            self._finish(self.sim.row["termination"] or "exit")
        finally:
            self.sim.close()

    def reset(self):
        self.pause()
        self._finish("reset")
        self.sim.reset()
        self._ready()

    def configure(self, *, controller=None, seed=None, layout=None, replay=None):
        """Controller/seed changes preserve the loaded replay. A new layout clears it."""
        if layout is None:
            layout = self.sim.layout
            replay = self.replay
        self.pause()
        self._finish("reconfigured")
        old = self.sim
        previous_step = old.env.tick
        old.close()
        try:
            self.sim = Simulation(layout, controller or old.controller,
                                  old.seed if seed is None else seed)
        except Exception:
            # IR-SIM owns global simulator state. Re-open the previous world
            # from its initial configuration if a selection fails to load.
            self.sim = Simulation(old.layout, old.controller, old.seed)
            self._ready()
            raise
        self.replay = replay
        if layout["scenario"] == CUSTOM:
            self.custom = layout["objects"]
        self._ready()
        if previous_step:
            self.message = "Configuration changed. New session ready."

    def pause(self):
        self.keys.clear()
        if self.status == "Running":
            self.status = "Paused"
            self.sim.paused = True

    def toggle(self):
        if self.status == "Running":
            self.pause()
        elif self.status in ("Ready", "Paused"):
            if self.status == "Ready" and self.recording:
                source = self.replay.name if self.replay else None
                self.writer = Recorder(self.sim, self.folder, source)
            self.status = "Running"
            self.message = ""
            self.sim.paused = False
            self.previous_start = None
            self.due = perf_counter() + DT

    def edit(self):
        if self.editor:
            layout = scene(CUSTOM, self.editor.objects)
            self.configure(layout=layout)
        elif self.status == "Ready" and not self.replay:
            self.editor = Editor(self.custom)
            self.status = "Editing"
            self.message = "Custom layout  ·  0.36 m disks  ·  0.10 m minimum gap"
        else:
            self.message = "Exit replay before editing" if self.replay else "Reset before editing"

    def tick(self):
        """Run at most one integration per call. Resume from now after overruns."""
        if self.status != "Running":
            return False
        start = perf_counter()
        if start < self.due:
            return False
        request = (self.replay.commands[self.sim.env.tick] if self.replay
                   else self.keys.command())
        row = self.sim.step(request)
        row["period_ms"] = ((start - self.previous_start) * 1000
                            if self.previous_start is not None else None)
        self.previous_start = start
        self._append_positions()
        end = perf_counter()
        self.due += DT
        if end > self.due:
            skipped = int((end - self.due) / DT) + 1
            self.missed += skipped
            self.due += skipped * DT
        row["missed"] = self.missed
        if self.replay and row["step"] == len(self.replay.commands) and not self.sim.done:
            row["termination"] = "Replay complete"
        if row["termination"]:
            self.status = "Ended"
            self.sim.paused = True
            self.keys.clear()
        if self.writer:
            try:
                self.writer.write(row)
                if self.status == "Ended":
                    self._finish(row["termination"])
            except OSError as exc:
                # Do not mark a partial recording complete or resume writing
                # after a gap. Keep the terminal state visible if one occurred.
                self.pause()
                self.recording = False
                self.message = f"Export interrupted: {exc}"
                print(self.message, flush=True)
                if self.writer:
                    writer, self.writer = self.writer, None
                    writer.log.close()
        return True

    def view(self, cursor=None):
        row = self.sim.row
        objects = row["objects"]
        scenario = self.sim.layout["scenario"]
        if self.editor:
            scenario = CUSTOM
            objects = self.editor.preview(cursor)
            row = dict(row, scan=[], state="EDITING", estimate=None, distance=None,
                       error=None, min_clearance=None)
        return dict(scenario=scenario, scenarios=list(LAYOUTS), controller=self.sim.controller,
                    controllers=CONTROLLERS, seed=self.sim.seed, seeds=SEEDS, status=self.status,
                    message=self.message, recording=self.recording, replay=bool(self.replay),
                    layers=self.layers, follower_trail=self.follower_trail,
                    target_trail=self.target_trail, measured_trail=self.measured_trail,
                    objects=objects, row=row)
