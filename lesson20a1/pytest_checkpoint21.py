"""Apply only the path-dialect adapter for the inherited adapter tests."""
from checkpoint21 import checkpoint, install, sim


def pytest_configure():
    sim.checkpoint = checkpoint
    install()
