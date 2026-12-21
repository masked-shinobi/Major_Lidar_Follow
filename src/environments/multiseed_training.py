"""Lesson 18. Sequential fixed-budget replications of notebook 12."""

from copy import deepcopy
from dataclasses import asdict
from pathlib import Path
from uuid import uuid4
from time import perf_counter, process_time
from importlib.metadata import version
import hashlib, json, pickle, random, re, gc, platform

import numpy as np
import pandas as pd
import torch
import psutil
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.callbacks import BaseCallback
from . import randomized_generalization as h
from .mixed_world_following_env_v4 import MixedWorldFollowingEnvV4

SEEDS = (51000101, 51000102, 51000103)
TEST = (52000101, 52000102, 52000103)
HOME = h.ROOT / "models/lesson18"
DOC = h.ROOT / "docs/multiseed_experimental_protocol.md"
LAST = h.ROOT / "results/metrics/target_occlusion_ablation_20261220_200347_2829c235"
ARCHIVE = "92673db5b30572de4ed0625e527155dac0257d28c8e22352a50b96a67c7b76dc"


def read(p):
    return json.loads(p.read_text(encoding="utf8"))


def require(test, message):
    if not test:
        raise ValueError(message)


def inventory(root):
    return {
        str(p.relative_to(root)): h.digest(p)
        for p in root.rglob("*")
        if p.is_file() and ".partial" not in str(p.relative_to(root))
    }


def verify(root, files):
    for key, digest in files.items():
        require(h.digest(root / key) == digest, f"Changed file {key}")


def history():
    prior = read(LAST / "integrity.json")
    require(prior["unchanged"], "Unverified Lesson 17")
    verify(LAST, prior["files"])
    verify(h.ROOT, prior["verified"])
    return {
        str(p): h.digest(p)
        for directory in (
            "models",
            "checkpoints",
            "src",
            "docs",
            "tests",
            "configs",
            "notebooks",
            "simulations",
            "scripts",
            "results",
        )
        for p in (h.ROOT / directory).rglob("*")
        if p.is_file()
        and HOME not in p.parents
        and "__pycache__" not in p.parts
        and ".ipynb_checkpoints" not in p.parts
        and "target_occlusion_multiseed_" not in str(p)
        and not p.name.startswith(("23_multiseed", "24_multiseed"))
    }


def used_seeds():
    used = {42}
    for directory in ("models", "results/metrics"):
        for p in (h.ROOT / directory).rglob("*.json"):
            if HOME in p.parents or "target_occlusion_multiseed_" in str(p):
                continue
            if p.name in (
                "config.json",
                "training.json",
                "scenario_manifest.json",
                "manifest.json",
                "seed_manifest.json",
            ):
                used.update(
                    map(
                        int,
                        re.findall(
                            r'"[\w]*seed\w*"\s*:\s*(\d+)',
                            p.read_text(encoding="utf8"),
                            re.I,
                        ),
                    )
                )
    return used


def config(smoke):
    c = h.CONFIG
    meta = read(h.MODELS / "Hybrid/training.json")
    verify(
        h.ROOT, {k: v for k, v in c["hashes"].items() if k.endswith((".py", ".yaml"))}
    )
    params = c["parameters"]
    require(
        h.digest(h.FILES[h.HYBRID]) == ARCHIVE == meta["snapshots"]["80000"]["sha256"],
        "Historical model",
    )
    require(
        meta["reward"] == c["rewards"]["Hybrid"]
        and meta["reward"]["physical_penalty"] == 100
        and meta["shield"] == asdict(h.SHIELD) == c["shield"]
        and c["threads"] == 2
        and c["worlds"] == [5, 6, 7]
        and c["probabilities"] == [1 / 3] * 3
        and c["horizon"] == 150
        and c["checkpoints"] == list(range(10000, 100001, 10000))
        and all(meta["sac"]["constructor"][k] == v for k, v in params.items()),
        "Training metadata mismatch",
    )
    for k, v in c["versions"].items():
        require(
            (platform.python_version() if k == "python" else version(k)) == v,
            f"Version mismatch {k}",
        )
    return dict(
        smoke=smoke,
        seeds=list(TEST if smoke else SEEDS),
        schedule=[1004, 1024] if smoke else c["checkpoints"][:8],
        reference_sha256=ARCHIVE,
        protocol=h.digest(DOC),
        original_constructor=meta["sac"]["constructor"],
        resolved_parameters={
            str(seed): dict(params, seed=seed) for seed in (TEST if smoke else SEEDS)
        },
        **{
            k: c[k]
            for k in (
                "parameters",
                "rewards",
                "shield",
                "threads",
                "horizon",
                "worlds",
                "probabilities",
                "versions",
            )
        },
    )


def environment():
    mixed = MixedWorldFollowingEnvV4(
        world_probabilities=tuple(h.CONFIG["probabilities"]),
        render_mode=None,
        max_episode_steps=150,
        reward_config=h.V4RewardConfig(**h.CONFIG["rewards"]["Hybrid"]),
    )
    return LiveMonitor(
        h.HybridResidualEnv(mixed, h.SHIELD), info_keywords=("world_id",)
    )


class LiveMonitor(Monitor):
    """Record just the current episode, including the generator before reset."""

    def reset(self, **kwargs):
        self.live = dict(
            seed=kwargs.get("seed"),
            before=deepcopy(self.unwrapped.np_random.bit_generator.state),
            actions=[],
        )
        return super().reset(**kwargs)

    def step(self, action):
        result = super().step(action)
        self.live["actions"].append(action.copy())
        return result


def fresh(seed, env):
    params = deepcopy(h.CONFIG["parameters"])
    params.update(seed=seed, train_freq=tuple(params["train_freq"]))
    model = h.SAC("MlpPolicy", env, **params)
    require(
        model.num_timesteps == model._n_updates == model.replay_buffer.size() == 0,
        "Expected fresh SAC",
    )
    return model


def fingerprint(model):
    return hashlib.sha256(
        b"".join(x.detach().cpu().numpy().tobytes() for x in model.actor.parameters())
    ).hexdigest()


def check(model, seed, n):
    require(
        (
            model.seed,
            model.num_timesteps,
            model._n_updates,
            model.observation_space.shape,
            model.action_space.shape,
        )
        == (seed, n, max(0, (n - 1000) // 4), (50,), (2,))
        and model.policy_kwargs["net_arch"] == [64, 64]
        and model.actor.activation_fn is torch.nn.ReLU
        and model.target_entropy == -2
        and model.buffer_size == 100000
        and model.learning_starts == 1000
        and model.batch_size == 128
        and model.gamma == 0.99
        and model.tau == 0.005
        and model.learning_rate == 0.0003
        and model.ent_coef == "auto"
        and model.gradient_steps == 1
        and model.train_freq.frequency == 4
        and model.train_freq.unit.value == "step"
        and str(model.device) == "cpu",
        "Incompatible model or training counters",
    )


def validate(path, seed, n):
    stamp = read(path / "checkpoint.json")
    require(
        stamp["seed"] == seed
        and stamp["step"] == n
        and set(stamp["files"])
        == {"model.zip", "state.pkl", "replay.pkl", "episodes.csv"},
        "Wrong checkpoint",
    )
    verify(path, stamp["files"])
    return stamp


def restore(path, env, seed, n):
    validate(path, seed, n)
    model = h.SAC.load(path / "model.zip", env=env, device="cpu", force_reset=False)
    check(model, seed, n)
    if model._n_updates:
        for opt in (
            model.actor.optimizer,
            model.critic.optimizer,
            model.ent_coef_optimizer,
        ):
            require(
                bool(opt.state)
                and all(
                    int(st["step"]) == model._n_updates for st in opt.state.values()
                ),
                "Optimizer restoration failed",
            )
    model.load_replay_buffer(path / "replay.pkl")
    require(model.replay_buffer.size() == n, "Replay count mismatch")
    with (path / "state.pkl").open("rb") as f:
        state = pickle.load(f)
    live = state["live"]
    env.unwrapped.np_random.bit_generator.state = live["before"]
    obs, _ = env.reset(seed=live["seed"])
    for action in live["actions"]:
        obs, _, terminated, truncated, _ = env.step(action)
        require(
            not (terminated or truncated),
            "Unexpected episode end during reconstruction",
        )
    np.testing.assert_array_equal(obs, model._last_obs[0])
    model.get_env()._reset_seeds()
    model.action_space.np_random.bit_generator.state = state["action"]
    random.setstate(state["python"])
    np.random.set_state(state["numpy"])
    torch.set_rng_state(state["torch"])
    return model, state


class Snapshots(BaseCallback):
    def __init__(self, folder, env, schedule, state, interrupt=False):
        super().__init__()
        self.folder, self.mon, self.schedule, self.state, self.interrupt = (
            folder,
            env,
            schedule,
            state,
            interrupt,
        )
        self.start, self.cpu = perf_counter(), process_time()
        self.elapsed, self.used = state["seconds"], state["cpu_seconds"]

    def _on_step(self):
        info = self.locals["infos"][0]
        self.state["interventions"] += int(info["intervention"])
        if "episode" in info:
            ep = info["episode"]
            self.state["episodes"].append(
                dict(
                    step=self.num_timesteps,
                    world=ep["world_id"],
                    reward=ep["r"],
                    length=ep["l"],
                )
            )
        return True

    def _on_rollout_start(self):
        n = self.model.num_timesteps
        if n in [0, *self.schedule[:-1]] and n > self.state["step"]:
            self.save()
            if self.interrupt and n == self.schedule[0]:
                raise InterruptedError("Smoke interruption")

    def _on_training_end(self):
        require(
            self.model.num_timesteps == self.schedule[-1], "Unexpected training end"
        )
        self.save()

    def save(self):
        model = self.model
        n = model.num_timesteps
        check(model, self.state["seed"], n)
        require(model.replay_buffer.size() == n, "Transition count")
        target = self.folder / f"step_{n:06d}"
        tmp = self.folder / (".partial" + uuid4().hex[:8])
        tmp.mkdir()
        model.save(tmp / "model.zip")
        model.save_replay_buffer(tmp / "replay.pkl")
        s = self.state
        s.update(
            step=n,
            updates=model._n_updates,
            seconds=self.elapsed + perf_counter() - self.start,
            cpu_seconds=self.used + process_time() - self.cpu,
            rss_mb=psutil.Process().memory_info().rss / 1e6,
        )
        pd.DataFrame(
            s["episodes"], columns=["step", "world", "reward", "length"]
        ).to_csv(tmp / "episodes.csv", index=False)
        with (tmp / "state.pkl").open("xb") as f:
            pickle.dump(
                dict(
                    **s,
                    live=self.mon.live,
                    python=random.getstate(),
                    numpy=np.random.get_state(),
                    torch=torch.get_rng_state(),
                    action=model.action_space.np_random.bit_generator.state,
                ),
                f,
            )
        h.save(
            tmp / "checkpoint.json",
            dict(
                **{k: v for k, v in s.items() if k != "episodes"}, files=inventory(tmp)
            ),
        )
        tmp.rename(target)
        print(s["seed"], n, "steps", model._n_updates, "updates", flush=True)


def run_seed(folder, seed, schedule, interrupt=False):
    folder.mkdir(exist_ok=True)
    saved = sorted(folder.glob("step_*"))
    expected = [0, *schedule]
    require(
        [p.name for p in saved] == [f"step_{i:06d}" for i in expected[: len(saved)]],
        "Checkpoint gap",
    )
    for p, n in zip(saved, expected):
        stamp = validate(p, seed, n)
    if saved and n == schedule[-1]:
        return stamp
    env = environment()
    try:
        if saved:
            print("Resuming", saved[-1], flush=True)
            model, state = restore(saved[-1], env, seed, n)
            state = {
                k: state[k] for k in (*[k for k in stamp if k != "files"], "episodes")
            }
        else:
            require(
                not any(folder.iterdir()),
                "Incomplete initialization. Inspect partial snapshot before recovery.",
            )
            model = fresh(seed, env)
            state = dict(
                seed=seed,
                initial_actor=fingerprint(model),
                seconds=0,
                cpu_seconds=0,
                interventions=0,
                episodes=[],
                step=-1,
            )
        callback = Snapshots(folder, env, schedule, state, interrupt)
        model.learn(
            total_timesteps=schedule[-1] - model.num_timesteps,
            reset_num_timesteps=not saved,
            callback=callback,
        )
        return validate(folder / f"step_{schedule[-1]:06d}", seed, schedule[-1])
    finally:
        env.close()


def figure(fig, path):
    import matplotlib.pyplot as plt

    for ext in ("png", "pdf"):
        fig.savefig(path.with_suffix("." + ext), dpi=300, bbox_inches="tight")
    plt.close(fig)


def locate(smoke=False):
    if smoke:
        return HOME / ("smoke_" + uuid4().hex[:10])
    runs = list(HOME.glob("production_*"))
    require(len(runs) <= 1, "Ambiguous production runs")
    return runs[0] if runs else HOME / ("production_" + uuid4().hex[:10])


def train(smoke=False):
    import matplotlib.pyplot as plt

    torch.set_num_threads(2)
    cfg = config(smoke)
    root = locate(smoke)
    print(root, flush=True)
    if not root.exists():
        require(not set(cfg["seeds"]) & used_seeds(), "Historical seed")
        before = history()
        root.mkdir(parents=True)
        h.save(root / "config.json", cfg)
        h.save(root / "training_seeds.json", dict(seeds=cfg["seeds"], archived=42))
        h.save(root / "historical.json", before)
    else:
        require(cfg == read(root / "config.json"), "Changed training plan")
        before = read(root / "historical.json")
        verify(h.ROOT, before)
        if (root / "integrity.json").exists():
            verify(root, read(root / "integrity.json")["files"])
            print("Already complete", root)
            return root
    rows = []
    fig, ax = plt.subplots(figsize=(8, 4))
    for i, seed in enumerate(cfg["seeds"]):
        folder = root / str(seed)
        if smoke and i == 0:
            try:
                run_seed(folder, seed, cfg["schedule"], True)
            except InterruptedError as exc:
                if str(exc) != "Smoke interruption":
                    raise
        row = run_seed(folder, seed, cfg["schedule"])
        rows.append({k: v for k, v in row.items() if k != "files"})
        curve = pd.read_csv(folder / f"step_{row['step']:06d}" / "episodes.csv")
        ax.plot(
            curve.step, curve.reward.rolling(20, min_periods=1).mean(), label=str(seed)
        )
        gc.collect()
    require(len({r["initial_actor"] for r in rows}) == 3, "Duplicate initialization")
    ax.set(
        xlabel="Transitions",
        ylabel="Return (trailing 20 episodes)",
        title="Smoke only" if smoke else "Residual SAC training",
    )
    ax.legend()
    figure(fig, root / "convergence")
    table = pd.DataFrame(rows)
    table.to_csv(root / "training_metrics.csv", index=False)
    (root / "experimental_report.txt").write_text(
        ("Smoke only" if smoke else "Fixed-budget training")
        + "\n"
        + table.to_string(index=False)
        + "\nCPU seconds and elapsed time cover committed learning segments. RSS sampled at checkpoints.\n"
    )
    verify(h.ROOT, before)
    proof = root / (".partial" + uuid4().hex[:8])
    h.save(proof, dict(unchanged=True, verified=len(before), files=inventory(root)))
    proof.rename(root / "integrity.json")
    return root
