"""Local streaming exports. Replays provide world data and target requests only."""

from datetime import datetime, timezone
import json
from pathlib import Path
from uuid import uuid4

from .keyboard import command_pair
from .worlds import validate
from .simulation import DT, ROOT

SESSIONS = ROOT / "interactive_sessions"
FORMAT = "lesson18a-1"


def utc():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def save_json(path, data):
    text = json.dumps(data, indent=2, allow_nan=False)
    with path.open("x", encoding="utf-8") as stream:
        stream.write(text + "\n")


class Recorder:
    def __init__(self, sim, folder=SESSIONS, source=None):
        name = datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid4().hex[:10]
        self.folder = folder / name
        self.folder.mkdir(parents=True)
        config = sim.configuration()
        config.update(format=FORMAT, started_utc=utc(), replay_of=source)
        save_json(self.folder / "session.json", config)
        (self.folder / "world.yaml").write_text(sim.yaml, encoding="utf-8")
        self.log = (self.folder / "ticks.jsonl").open("x", encoding="utf-8", buffering=1)
        try:
            self.write(sim.row)
        except BaseException:
            self.log.close()
            raise

    def write(self, row):
        self.log.write(json.dumps(dict(row, timestamp_utc=utc()), allow_nan=False) + "\n")

    def finish(self, row, reason):
        self.log.close()
        totals = {k: row[k] for k in ("step", "time_s", "following_pct", "mae",
                                      "min_clearance", "interventions", "unresolved_count",
                                      "collisions", "boundaries", "missed")}
        save_json(self.folder / "summary.json", dict(totals, ended_utc=utc(), reason=reason))


class Replay:
    """Validate a closed export. Never load a checkpoint or execute code from it."""

    def __init__(self, path):
        path = Path(path)
        folder = path if path.is_dir() else path.parent
        self.name = folder.name
        try:
            config = json.loads((folder / "session.json").read_text(encoding="utf-8"))
            if config["format"] != FORMAT or config["dt"] != DT:
                raise ValueError("Unsupported replay format or timestep")
            self.layout = config["world"]
            validate(self.layout)
            self.commands = []
            with (folder / "ticks.jsonl").open(encoding="utf-8") as stream:
                for tick, line in enumerate(stream):
                    row = json.loads(line)
                    if row["step"] != tick:
                        raise ValueError("Missing or reordered target commands")
                    if tick:
                        self.commands.append(command_pair(row["target_request"]))
            summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
            if not self.commands or len(self.commands) != summary["step"]:
                raise ValueError("Empty or truncated replay")
        except (KeyError, TypeError, IndexError, OverflowError) as exc:
            raise ValueError("Invalid session data") from exc
