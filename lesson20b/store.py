"""Canonical identities and atomic, resumable records."""
import hashlib
import json
import os
from pathlib import Path
from time import time_ns

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parent


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def encoded(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def signature(value):
    return hashlib.sha256(encoded(value).encode()).hexdigest()


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(json.dumps(value, indent=2, allow_nan=False) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


def freeze(path, value):
    if path.exists():
        if load(path) != value:
            raise ValueError(f"Frozen manifest differs: {path}")
    else:
        write(path, value)


def completed(folder, identity):
    record = folder / "result.json"
    if not record.exists():
        return None
    result = load(record)
    if result["identity"] != identity:
        raise ValueError(f"Result identity mismatch: {folder}")
    if result["reason"] == "error":
        return None
    for name, checksum in result["artifacts"].items():
        if digest(folder / name) != checksum:
            raise ValueError(f"Result checksum mismatch: {folder / name}")
    return result


def prepare(folder, identity):
    value = completed(folder, identity)
    if value is not None:
        return value
    if folder.exists():
        folder.rename(folder.with_name(f"interrupted-{folder.name}-{time_ns()}"))
    folder.mkdir(parents=True)
    write(folder / "identity.json", identity)
    return None


def finish(folder, identity, result):
    artifacts = {p.relative_to(folder).as_posix(): digest(p)
                 for p in sorted(folder.rglob("*")) if p.is_file() and p.name != "result.json"}
    result = dict(result, identity=identity, artifacts=artifacts)
    write(folder / "result.json", result)
    return result
