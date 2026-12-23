"""Capture the exact runtime, inherited code and installed robot assets."""
from importlib.metadata import distributions
import os
from pathlib import Path
import platform
import subprocess

from apps.interactive_robot_sim.worlds import FOLLOWER, TARGET
from benchmark import CONFIGS, DT, N, legacy_digests
from store import PROJECT, ROOT, digest, freeze


def environment():
    packages = subprocess.check_output(
        ["dpkg-query", "-W", "-f=${binary:Package}\t${Version}\n"], text=True
    ).splitlines()
    relevant = ("ros-jazzy-", "libgz-", "gz-", "libogre", "libsdformat", "mesa-", "libgl1-mesa")
    return dict(
        os_release=dict(platform.freedesktop_os_release()),
        python=platform.python_version(),
        platform=platform.machine(),
        python_packages=sorted([d.metadata["Name"], d.version] for d in distributions()
                               if d.metadata["Name"]),
        native_packages=[p for p in packages if p.startswith(relevant)],
    )


def hashes(paths, root):
    return {p.relative_to(root).as_posix(): digest(p) for p in sorted(set(paths))}


def create():
    workspace = Path(os.environ["FOLLOW_WS"])
    system = Path("/")
    project_files = [*[ROOT / name for name in ("benchmark.py", "scenario_design.py", "store.py", "manifest.py", "paired_stats.py")], ROOT / "run.sh", ROOT / "registration.json",
                     ROOT / "independence.json", ROOT / "nominal-shortlist.json", ROOT / "PROTOCOL.md",
                     *list((PROJECT / "src").rglob("*.py")),
                     *list((PROJECT / "apps/interactive_robot_sim").rglob("*.py")),
                     *list((PROJECT / "simulations/2d/worlds").glob("*.yaml"))]
    inherited = {
        "lesson20a1": ("checkpoint21.py", "refinement.py"),
        "lesson20a": ("candidate.py", "gazebo_backend.py"),
        "lesson19f": ("contact_routes.py", "episode.py", "geometry.py", "register.py"),
        "lesson19e": ("backends.py",),
        "lesson19d/follow_sim": ("generate.py", "nodes/common.py", "nodes/controller.py", "nodes/detector.py", "nodes/adapter.py"),
    }
    for directory, names in inherited.items():
        project_files.extend(PROJECT / directory / name for name in names)
    workspace_files = [workspace / "env.sh", *[
        path for path in (workspace / "install/follow_sim/share/follow_sim/models").rglob("*")
        if path.is_file()
    ]]
    freeze(ROOT / "freeze.json", dict(
        version="20B.1",
        historical_git_head=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=PROJECT, text=True).strip(),
        checkpoints=legacy_digests(),
        configurations={label: dict(controller=mode, training_seed=seed) for label, (mode, seed) in CONFIGS.items()},
        controller=dict(primary="Original Hybrid V4", classical="original obstacle-aware nominal policy",
                        actor="Frozen deterministic SAC", observation_dimensions=50,
                        observation_groups=["36 lidar", "4 target position/velocity", "2 follower twist",
                                            "4 wall ranges", "2 previous command", "2 classical command"],
                        residual_limit=[.10, .30], physical_v=[0, .60], physical_w=[-1.50, 1.50],
                        recovery="Original V4 search and confirmation observer", safety_filter="V4",
                        desired_distance_m=1., tolerance_m=.20, interval_s=DT, steps=N,
                        limitations=["visible restart collision in Lesson 16C regression",
                                     "moving disk contact at tick 114 in Lesson 19F Gazebo"]),
        geometry=dict(arena_m=[10, 10], follower=FOLLOWER, target=TARGET,
                      gazebo=dict(follower_radius_m=.2, target_radius_m=.25,
                                  follower_height_m=.14, target_height_m=.26, wheel_radius_m=.06,
                                  wheel_separation_m=.30, caster_radius_m=.025, chassis_mass_kg=4.,
                                  obstacle_pool=[[True, .36, 2], [False, .36, 4], [False, .4, 1], [False, .45, 6]])),
        simulators=dict(ir="IR-SIM, archived LiveWorld and dynamic geometry, Euler step 0.1 s",
                        gazebo="Gazebo Sim 8 / Harmonic, ROS 2 Jazzy, SDF 1.10, OGRE2, 20 × 0.005 s per tick",
                        sensor="36 planar rays, 0.05–6 m, 10 Hz; world odom and bumper at 50 Hz",
                        common="Phase B visibility and registered blackout; target command echo in Gazebo",
                        ros_domain_id=95, process_threads=1),
        dependencies=environment(),
        project_files=hashes(project_files, PROJECT),
        workspace_files=hashes(workspace_files, workspace),
        system_files=hashes([system / "opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge"], system),
    ))
