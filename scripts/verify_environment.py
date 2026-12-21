"""Run isolated smoke checks without training or opening a window."""
import importlib
import io
import os
import sys
from importlib.metadata import PackageNotFoundError, version
from pathlib import Path


def check_python():
    print(sys.version)
    expected = Path(__file__).resolve().parents[1] / ".venv"
    assert sys.version_info[:2] in {(3, 11), (3, 12)}
    assert Path(sys.prefix).resolve() == expected.resolve()
    assert sys.prefix != sys.base_prefix


def check_science():
    import numpy as np
    import pandas as pd
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    assert np.arange(4).sum() == 6
    assert pd.DataFrame({"value": [2, 4]}).value.mean() == 3
    figure = Figure()
    canvas = FigureCanvasAgg(figure)
    figure.subplots().plot([0, 1], [0, 1])
    output = io.BytesIO()
    canvas.print_png(output)
    assert output.getvalue().startswith(b"\x89PNG")


def check_torch():
    import torch
    import torchvision

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"PyTorch device: {device}, CUDA runtime: {torch.version.cuda}")
    if device.type == "cuda":
        print(torch.cuda.get_device_name(device))
    assert (torch.arange(4, device=device) ** 2).sum().item() == 14
    boxes = torch.tensor([[0.0, 0.0, 1.0, 1.0]])
    assert torchvision.ops.nms(boxes, torch.ones(1), 0.5).tolist() == [0]


def check_gymnasium():
    import gymnasium as gym

    env = gym.make("Pendulum-v1")
    try:
        observation, _ = env.reset(seed=42)
        assert env.observation_space.contains(observation)
        observation, *_ = env.step(env.action_space.sample())
        assert env.observation_space.contains(observation)
    finally:
        env.close()


def check_algorithms():
    from stable_baselines3 import A2C, DDPG, DQN, PPO, SAC, TD3
    from sb3_contrib import RecurrentPPO

    print(", ".join(cls.__name__ for cls in (DQN, PPO, A2C, SAC, TD3, DDPG, RecurrentPPO)))


def check_torchrl():
    import torch
    from tensordict import TensorDict
    from torchrl.envs import EnvBase

    assert EnvBase is not None
    assert TensorDict({"value": torch.ones(2)}, batch_size=[2])["value"].sum().item() == 2


def check_pygame():
    os.environ["SDL_VIDEODRIVER"] = "dummy"
    os.environ["SDL_AUDIODRIVER"] = "dummy"
    import pygame

    pygame.init()
    try:
        assert pygame.display.set_mode((16, 16)).get_size() == (16, 16)
    finally:
        pygame.quit()


def main():
    packages = """pip setuptools wheel notebook jupyterlab ipykernel ipywidgets nbconvert
        numpy pandas scipy matplotlib seaborn sympy scikit-learn pillow tqdm pyyaml
        torch torchvision gymnasium stable-baselines3 sb3-contrib torchrl tensordict
        tensorboard optuna pygame shapely opencv-python ir-sim pytest pytest-cov ruff
        black pre-commit""".split()
    failed = False
    for package in packages:
        try:
            print(f"{package}=={version(package)}")
        except PackageNotFoundError:
            print(f"FAIL {package} missing")
            failed = True

    checks = {
        "Python and virtual environment": check_python,
        "NumPy, Pandas and Matplotlib": check_science,
        "PyTorch and torchvision": check_torch,
        "Gymnasium": check_gymnasium,
        "Stable-Baselines3 algorithms": check_algorithms,
        "TorchRL and TensorDict": check_torchrl,
        "Pygame": check_pygame,
        "IR-SIM": lambda: importlib.import_module("irsim"),
        "OpenCV": lambda: importlib.import_module("cv2"),
        "TensorBoard": lambda: importlib.import_module("tensorboard.program"),
    }
    for name, check in checks.items():
        try:
            check()
            print(f"PASS {name}")
        except Exception as error:
            print(f"FAIL {name} ({type(error).__name__}) {error}")
            failed = True
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())

