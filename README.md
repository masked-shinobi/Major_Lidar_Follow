# Major Project — AI/ML environment

Run the PowerShell commands from the project root. The existing .venv uses Python 3.12.6. Python 3.11 is preferred for a fresh environment.

## Finish dependency installation

The managed shell could not reach PyPI, the official PyTorch wheel index or GitHub. Run these commands from a project session with approved access to those sources.

```powershell
$projectPy = '.\.venv\Scripts\python.exe'
& $projectPy -m pip install --index-url https://pypi.org/simple --upgrade pip setuptools wheel
& $projectPy -m pip install --index-url https://download.pytorch.org/whl/cpu torch==2.8.0 torchvision==0.23.0
& $projectPy -m pip install --index-url https://pypi.org/simple -r requirements.txt
& $projectPy -m pip check
& $projectPy scripts/verify_environment.py
```

After installation, a clean pip check and passing smoke tests, refresh the lock snapshot with:

```powershell
& $projectPy -m pip freeze --all | Set-Content -Encoding ascii requirements-lock.txt
```

To reproduce a complete CPU lock, install the PyTorch CPU pair from its official index first, then install the lock from PyPI. The current snapshot contains only the venv bootstrap package.

The CPU pair is appropriate for the inspected Intel Iris Xe system. On an NVIDIA host, verify the driver with nvidia-smi, then select a driver-compatible wheel index from the [official PyTorch version matrix](https://pytorch.org/get-started/previous-versions/). For example, the 2.8.0 pair is published for CUDA 12.6 as shown below. Use a separate GPU dependency file and lock with matching CUDA build pins.

```powershell
& $projectPy -m pip install --index-url https://download.pytorch.org/whl/cu126 torch==2.8.0 torchvision==0.23.0
```

## Jupyter and TensorBoard

```powershell
.\.venv\Scripts\Activate.ps1
python -m ipykernel install --sys-prefix --name major-project-ai-ml --display-name "Major Project - AI ML"
python -m notebook
python -m jupyterlab
python -m tensorboard.main --logdir logs
python scripts/verify_environment.py
python -m nbconvert --execute --to notebook --stdout --ExecutePreprocessor.kernel_name=major-project-ai-ml notebooks/00_environment_check.ipynb
```

Run each server in its own terminal. The project interpreter is configured in .vscode/settings.json. Select the Major Project - AI ML kernel in VS Code. If activation is restricted, run the same commands with .\.venv\Scripts\python.exe.

## IR-SIM

The [official IR-SIM repository](https://github.com/hanruihua/ir-sim) documents installation via pip and examples in its usage directory. The PyPI package is ir-sim and the import is irsim. Clone into the existing empty placeholder after GitHub access is restored.

```powershell
git clone https://github.com/hanruihua/ir-sim.git references/ir-sim
git -C references/ir-sim rev-parse HEAD
```

Use an example YAML from the checkout to smoke-test the simulator. For IR-SIM 2.12, call irsim.make with the example path and headless=True, then call step and end. Use display=False for offscreen rendering. See the [IR-SIM environment documentation](https://ir-sim.readthedocs.io/en/v2.12.1/usage/make_environment.html).

See [SETUP_REPORT.md](SETUP_REPORT.md) for the verification results and future robotics plan.

## Simulations and results

- [Interactive IR-SIM](apps/interactive_robot_sim/README.md) includes a manual dashboard and replay support. [Recorded sessions](interactive_sessions/) contain commands, traces and summaries.
- [Lesson 19D](lesson19d/README.md) runs seven scenarios in ROS 2 Jazzy and Gazebo Harmonic. The [report](lesson19d/REPORT.md) links to test evidence.
- [Lesson 19E](lesson19e/README.md) compares IR-SIM and Gazebo. See the [smoke verification](lesson19e/VERIFICATION.md) and the [saved runs](lesson19e/runs/). The full run is a partial snapshot.
- [Earlier results](results/) include evaluation metrics, plots, scenario definitions and trajectory data.
