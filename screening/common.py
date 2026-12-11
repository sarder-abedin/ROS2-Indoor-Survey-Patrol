"""Paths and settings the screening tools share. Standard library and PyYAML only."""

import importlib.util
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRINGUP = os.path.join(REPO, "src", "survey_patrol_bringup")
DATA = os.environ.get("SURVEY_DATA_DIR", os.path.join(REPO, "data"))   # git-ignored
DATASET = os.path.join(DATA, "dataset")
TRAIN_RUNS = os.path.join(DATA, "train")
DETECTOR = os.path.join(DATA, "detector.pt")       # the trained model ./run train keeps
WEIGHTS = os.path.join(REPO, "weights")              # ./run setup downloads into it
BASE_WEIGHTS = os.path.join(WEIGHTS, "yolo26n.pt")   # weights.lock
LOGS = os.environ.get("SURVEY_LOGS_ROOT", os.path.expanduser("~/survey_logs"))


def load_module(name, path):
    """A module from a file that is not on the import path (scripts/settings.py ...)."""
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def settings(run=None):
    """scenario.yaml, checked (scripts/settings.py). With a run folder: with the warehouse that
    run ran in (its warehouse.txt), so a run is always scored against its own building."""
    module = load_module("survey_settings", os.path.join(REPO, "scripts", "settings.py"))
    return module.load_for_run(run) if run else module.load()


def warehouse():
    """src/survey_patrol_bringup/scripts/make_warehouse.py (the world's one description)."""
    return load_module("make_warehouse", os.path.join(BRINGUP, "scripts", "make_warehouse.py"))


def quiet_ultralytics():
    """Before `import ultralytics`: it must never download or install anything during a tool.

    YOLO_CONFIG_DIR=weights/: ultralytics keeps its settings in weights/Ultralytics/ and finds
    the font it wants there (Arial.ttf, downloaded by ./run setup, weights.lock); without it,
    every training would download the font. YOLO_OFFLINE: no usage events, no online checks.
    YOLO_AUTOINSTALL=false: it never pip-installs a missing package by itself.
    """
    os.environ.setdefault("YOLO_CONFIG_DIR", WEIGHTS)
    os.environ["YOLO_OFFLINE"] = "1"
    os.environ["YOLO_AUTOINSTALL"] = "false"


def pick_device(want="auto"):
    """The device to run YOLO on: ("0", what) for the first GPU when it works, else ("cpu", why).

    want: "auto" (the GPU if it works), "cpu", or a GPU number ("0"). A GPU must pass a small
    test (a matrix product on it), not only be listed: a ROCm GPU that the PyTorch build does not
    support is listed but fails at its first kernel. AMD GPUs (ROCm) and NVIDIA GPUs (CUDA) are
    both "cuda" devices in PyTorch. Never fails: the CPU is the failsafe."""
    if str(want) == "cpu":
        return "cpu", "the CPU (asked)"
    import torch
    build = f"ROCm {torch.version.hip}" if torch.version.hip else (
        f"CUDA {torch.version.cuda}" if torch.version.cuda else "CPU only")
    if not torch.cuda.is_available():
        return "cpu", f"the CPU: PyTorch ({torch.__version__}, {build}) sees no usable GPU"
    index = 0 if str(want) == "auto" else int(want)
    try:
        x = torch.ones(256, 256, device=f"cuda:{index}")
        (x @ x).sum().item()
        name = torch.cuda.get_device_name(index)
    except Exception as exc:   # any failure of the GPU test means: use the CPU
        first = (str(exc).splitlines() or [type(exc).__name__])[0]
        return "cpu", f"the CPU: the GPU test failed ({build}): {first}"
    return str(index), f"GPU {index}: {name} ({build})"


def need_file(path, how):
    if not os.path.isfile(path):
        print(f"missing: {path}\n  {how}", file=sys.stderr)
        sys.exit(1)
