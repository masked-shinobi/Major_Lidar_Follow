"""Read the immutable Windows manifest portably without changing its hashes."""
from pathlib import PureWindowsPath

from backends import sim


def checkpoint(seed):
    if seed not in sim.SEEDS:
        raise ValueError('Unknown checkpoint')
    index = sim.SEEDS.index(seed)
    training = sim.training
    path = (training.h.FILES[training.h.HYBRID] if seed == 42 else
            sim.PRODUCTION / str(seed) / 'step_080000/model.zip')
    record = training.read(sim.EVALUATION / 'model_manifest.json')[
        'Historical' if seed == 42 else f'Seed {index}']
    archived = PureWindowsPath(record['path'])
    expected = path.relative_to(sim.ROOT).parts
    if (tuple(archived.parts[-len(expected):]) != expected or record['seed'] != seed
            or record['steps'] != 80000 or training.h.digest(path) != record['sha256']):
        raise ValueError(f'Frozen checkpoint verification failed for {seed}')
    return path, record['sha256']


def install():
    # The inherited live policy imports this function by name.
    import controller
    controller.checkpoint = checkpoint
