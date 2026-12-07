# Training the detector, and the GPU

This file tells you how to make the training pictures, train the YOLO detector, and screen a
survey. It also tells you how to install PyTorch for your GPU, and what to do when something
fails. Every fault in the debugging table was found in a real run on 2026-12-07.

Contents: [The process](#the-process), [1. Make the pictures](#1-make-the-pictures),
[2. Train](#2-train), [3. Screen a survey](#3-screen-a-survey),
[Train again](#train-again), [PyTorch and the GPU](#pytorch-and-the-gpu),
[Debugging](#debugging).

## The process

Three commands, in this order. They run in the project's venv (`.venv`), never in a ROS node.

| Command | Input | Output | Time (real PC) |
|---|---|---|---|
| `./run dataset` | the warehouse description, Gazebo | `data/dataset/` (1000 pictures with labels) | about 8 minutes |
| `./run train` | `data/dataset/`, `weights/yolo26n.pt` | `data/detector.pt` | minutes on the GPU (not measured) |
| `./run screen` | a survey recording, `data/detector.pt` | `<run>/survey/assets.yaml`, `screening.txt` | 3 s on the GPU |

`data/` is not in git. Nothing is downloaded during these commands: `./run setup` downloads the
base weights once (`weights.lock`, checked by sha256).

The true asset positions (`maps/warehouse_assets.yaml`) are used for two things only: the labels
of the training pictures, and the score of the screening. The asset list never uses them.

Before you start, run `./run doctor`. These lines must be green:

```
ok       requirements.txt installed (ortools, ultralytics, torch)
ok       PyTorch 2.14.1+rocm7.2: ./run train uses GPU 0: AMD Radeon RX 9060 XT (ROCm 7.2.53211)
ok       model weights (weights.lock)
```

The PyTorch line can also say the CPU. Training then works, but it is slow (see
[PyTorch and the GPU](#pytorch-and-the-gpu)).

## 1. Make the pictures

```
./run dataset                 # 1000 pictures, seed from scenario.yaml (seeds.dataset)
./run dataset --count 2000    # more pictures
./run dataset --seed 7        # other camera places
```

What it does:

1. It starts Gazebo without a window (`gz sim -s`) with `worlds/warehouse_dataset.sdf`. In this
   copy of the warehouse, each asset has a label with its class. A free camera has the same
   field of view as the drone's camera (1.204 rad, 1280 x 720).
2. It listens to the camera's topic (`/dataset/boxes`). Gazebo renders a camera only while a
   program listens to it.
3. For each picture, it moves the camera to a seeded place (`set_pose`). Most places look at an
   asset from 1.5 to 9 m, at 0.8 to 3.5 m height. Places inside solids are skipped.
4. It waits for three new frames and keeps the middle one. Gazebo saves the picture and the
   visible box of each asset in the same frame, so the labels always match the picture.
5. It writes YOLO labels: 85 % for training, 15 % for validation. Boxes smaller than 8 px are
   dropped.

It prints one line for every 50 pictures, then the boxes per class.

**Check it.** Look at the pictures in `data/dataset/preview/`. Each asset must have one green
box with its class name. A pump is several parts, but it must have one box.

**When it recovers by itself:**
- Gazebo's reply to a move can get lost. The tool continues and uses the picture.
- When no new picture comes in 15 s, the tool starts Gazebo again and takes the same picture
  again (at most 5 times). It prints `starting it again`.

The end of the run says how many replies were lost and how many restarts there were.

## 2. Train

```
./run train                   # 30 epochs, 640 px, batch 16, GPU if it works
./run train --epochs 60       # longer
./run train --batch 8         # less GPU memory
./run train --device cpu      # force the CPU
```

What it does:

1. It chooses the device. The GPU must be visible to PyTorch, and a small test on it (a matrix
   product) must pass. Else it uses the CPU and says why. The first line says which:
   `train: on GPU 0: AMD Radeon RX 9060 XT (ROCm 7.2.53211)`.
2. It trains YOLO26 nano from the COCO weights (`weights/yolo26n.pt`) on the warehouse classes,
   with the seed from `scenario.yaml` (`seeds.training`).
3. If training fails on the GPU (memory, a missing kernel), it starts again on the CPU from the
   base weights. It prints `training again on the CPU`.
4. It copies the best model to `data/detector.pt` and checks it on the validation pictures.

The last lines give the result on the validation pictures. The real run on 2026-12-07:

```
train: on the validation pictures: precision 0.99, recall 0.94, mAP50 0.96
```

Precision: the part of the boxes found that are right. Recall: the part of the true boxes that
were found. mAP50: both together, over all confidence levels. Values above 0.9 are good.

Ultralytics' own files (`results.csv`, the weights of each epoch) are in `data/train/run/`.
Ultralytics' settings are in `weights/Ultralytics/settings.json`. The tools set
`YOLO_OFFLINE=1` and `YOLO_AUTOINSTALL=false`, so ultralytics does not go online or install
packages. Training uses `plots=False` and `amp=False` for the same reason.

## 3. Screen a survey

```
./run screen                          # the last run (~/survey_logs/latest)
./run screen ~/survey_logs/<run>      # another run
```

What it does:

1. It reads the survey's recording (`survey/bag`, MCAP) with rosbag2_py: for each picture, the
   colour picture, the depth picture, both camera infos and the camera's pose on the map.
2. YOLO finds the boxes in each picture (confidence at least 0.5).
3. For each box, the depth picture gives the distance (the near 30 % of samples in the middle of
   the box). The camera's pose puts the point on the map. Points farther than 12 m are dropped.
4. Points of the same class within 0.7 m (more for large assets) are one asset. An asset needs
   at least 2 views.
5. The map position becomes a warehouse position through the drone's dock. The fault table
   (`scenario.yaml`) marks the suspects.
6. It scores the list against the true assets: a found asset counts when it has the right class
   and is within 1 m of the true asset's box.

Output in `<run>/survey/`:
- `assets.yaml`: the asset list (the rover's input in step 6);
- `assets/`: the best picture of each asset, with its box;
- `screening.txt`: the score.

Passed when precision and recall are both at least 0.8 (`PASS` on the last line). The real run
on 2026-12-07: 22 found, 18 real; precision 0.82, recall 1.00.

**Tuning.** Change one at a time, then run `./run screen` again (it takes seconds):

| Option | Default | Higher | Lower |
|---|---|---|---|
| `--conf` | 0.5 | fewer false boxes, may miss assets | more boxes, more false ones |
| `--min-views` | 2 | fewer false assets, may drop real ones seen rarely | more false assets |
| `--merge-m` | 0.7 | near assets of one class may become one | one asset may become two |
| `--max-range` | 12 | far views count (less exact depth) | only near views count |

On 2026-12-07, the 4 false assets had 2 or 3 views, but one real gauge (W3) also had 3. So
`--min-views 4` would remove the false ones and also lose W3.

## Train again

Make new pictures and train again when:
- the warehouse changes (`maps/warehouse.yaml`), or a class is added;
- the drone's camera changes (field of view, size);
- the screening misses assets that the preview pictures show.

```
./run dataset && ./run train && ./run screen
```

`./run dataset` deletes the old `data/dataset/` first. `./run train` replaces
`data/detector.pt`. To start from nothing: `rm -rf data/`.

## PyTorch and the GPU

### Which build setup installs

Setup step 5 installs PyTorch with uv (`uv pip install --torch-backend <build>`). The build is
`TORCH_BACKEND`. The default is `auto`, and after the first time it is the build chosen last
(`.venv/torch-backend`).

| Your PC | Build | torch | How |
|---|---|---|---|
| AMD GPU | ROCm 7.2 | 2.14.1 | `auto`, or `TORCH_BACKEND=rocm7.2 SETUP_STEPS=5 ./run setup` |
| NVIDIA GPU | CUDA | 2.15.0 | `auto`, or `TORCH_BACKEND=cu130 SETUP_STEPS=5 ./run setup` (not tested) |
| No GPU | CPU | 2.15.0 | `auto`, or `TORCH_BACKEND=cpu SETUP_STEPS=5 ./run setup` |

When the GPU build cannot be installed, setup prints a warning and installs the CPU build (the
failsafe). It keeps the build you asked for in `.venv/torch-backend`, so the next setup tries
the GPU build again.

A GPU build is several GB to download. The CPU build is about 300 MB.

### AMD GPUs (ROCm)

What the PC needs:

1. The `amdgpu` kernel driver (Ubuntu has it). Check: `ls -l /dev/kfd /dev/dri/renderD*`.
   `/dev/kfd` must exist.
2. Your user in the groups `render` and `video`. Check: `groups`. Fix:
   `sudo usermod -aG render,video $USER`, then log out and log in again.

You do not need to install ROCm. PyTorch's ROCm build brings its own ROCm libraries. Setup
finds the GPU with `rocm_agent_enumerator` when ROCm is installed. Else it reads the GPU from the
kernel (`/sys/class/kfd/kfd/topology`): for example `gfx1200` for a Radeon RX 9060 XT.

**Why the ROCm build has its own torch pin.** PyTorch's ROCm index has no torch 2.15.0 for
Python 3.14. The listing on 2026-12-07:

| Index | torch for Python 3.14 |
|---|---|
| rocm7.2 | 2.12.0 to 2.14.1 |
| rocm7.1 | 2.12.0 to 2.13.0 |
| rocm6.4, 7.0, 7.3, 7.4, 7.5 | none |

So `requirements-rocm.txt` pins `torch==2.14.1` and `torchvision==0.29.1` (the torchvision
made for torch 2.14.1). Setup gives it to uv with `--overrides`, only for a ROCm build.

**Move to a newer torch when the ROCm index has one.** List what the index has:

```
for v in 7.2 7.3 7.4; do
  printf "rocm$v: "
  curl -s https://download.pytorch.org/whl/rocm$v/torch/ \
    | grep -o 'torch-2\.1[4-9]\.[0-9]*+rocm[0-9.]*-cp314-cp314-manylinux[^"#<]*x86_64\.whl' \
    | sed 's/-cp314.*//' | sort -uV | tr '\n' ' '
  echo
done
```

Then change `requirements-rocm.txt` (torch, and the torchvision release for it: its PyPI page
names the torch it needs), and `ROCM_BACKEND` in `scripts/setup.sh` if the index changed. Run
`TORCH_BACKEND=rocm7.x SETUP_STEPS=5 ./run setup` and `./run doctor`.

### Check the GPU by hand

```
.venv/bin/python -c "import torch; print(torch.__version__, torch.version.hip, torch.cuda.is_available()); print(torch.cuda.get_device_name(0))"
```

Good output on the RX 9060 XT: `2.14.1+rocm7.2 7.2.53211 True`, then
`AMD Radeon RX 9060 XT`. In PyTorch, AMD GPUs are `cuda` devices: this is correct.

`./run doctor` does the same check and also runs the small GPU test that `./run train` runs.

## Debugging

### Faults found in the real runs

| What you see | Cause | Fix |
|---|---|---|
| `./run dataset` waits after "starting Gazebo" and no `gz_raw/images` folder appears | Gazebo renders a camera only while a program listens to it. Saving pictures does not count. | Fixed (PR #17): the tool listens to `/dataset/boxes`. |
| `./run dataset` stops at picture N: "Gazebo did not move the camera or save a picture"; `gazebo.log`: `RecvSrvRequest() error sending response: Host unreachable` | Gazebo made the move, but its reply came after the asking `gz service` stopped waiting. | Fixed (PR #18): a lost reply does not stop the run. A stalled Gazebo is started again. |
| `./run train`: "on the CPU: PyTorch (2.15.0+cpu, CPU only) sees no usable GPU", on a PC with an AMD GPU | Setup installed the CPU build. uv's `auto` finds an AMD GPU only with ROCm installed. | Fixed (PR #19, #20): setup finds the GPU from the kernel and installs the ROCm build. Doctor warns. |
| Setup: "there is no version of torch==2.15.0" with `TORCH_BACKEND=rocm7.2` | The ROCm index has no torch 2.15.0 for Python 3.14. | Fixed (PR #20): `requirements-rocm.txt` pins torch 2.14.1. |
| `./run screen`: `RepresenterError: cannot represent an object, np.float64(...)` | rclpy gives `CameraInfo.k` as a numpy array. The YAML writer cannot write numpy numbers. | Fixed (PR #21): plain Python numbers. |

### Other problems

| What you see | What to do |
|---|---|
| Doctor: "PyTorch ... is the CPU build, but this PC has an AMD GPU" | `TORCH_BACKEND=rocm7.2 SETUP_STEPS=5 ./run setup`. If it prints the CPU failsafe warning, read the uv error above it. |
| Setup ends with `GPU usable: False` on the ROCm build | Check `/dev/kfd` and `groups` ([AMD GPUs](#amd-gpus-rocm)). Log out and in after `usermod`. |
| Doctor: "a GPU build, but ./run train will use the CPU", with "the GPU test failed" | The ROCm build does not support this GPU. For an older Radeon that ROCm does not list, AMD's workaround: `export HSA_OVERRIDE_GFX_VERSION=10.3.0` (RDNA2) or `11.0.0` (RDNA3) before `./run train`. Not tested here. |
| `./run train`: "training on the GPU failed: ... out of memory", then "training again on the CPU" | Stop it (Ctrl+C) and train with less memory: `./run train --batch 8`. |
| `./run train` is very slow | It runs on the CPU (see its first line). Measured on 4 CPU cores: about 3 s per batch of 16, 1 to 1.5 hours for 30 epochs. |
| `./run dataset` stops: "no /world/warehouse_dataset/set_pose service" | Gazebo did not start the world. Read `data/dataset/work/gazebo.log`. Check `gz sim` with `./run doctor` (Gazebo section). |
| `./run dataset` stops: "Gazebo saved no picture ... the camera does not render" | Read `data/dataset/work/gazebo.log`. Gazebo needs a working OpenGL/EGL driver to render without a window. |
| `./run screen`: "missing: .../survey/bag/metadata.yaml" | The survey recording was not closed. Run a survey again: `./run`. |
| `./run screen`: "missing: data/detector.pt" | Train first: `./run dataset`, then `./run train`. |
| `./run screen`: `NOT YET` | Read the false and missed lists in `screening.txt`. Look at the preview pictures, then tune (see [Tuning](#3-screen-a-survey)) or train again with more pictures. |
| `DeprecationWarning: Use read_next_ext()` | Harmless (rosbag2_py). |

### Logs to send when you ask for help

- `./run doctor` (all of it);
- the last 40 lines of the command that failed;
- for `./run dataset`: `tail -n 40 data/dataset/work/gazebo.log`;
- for the GPU: the output of the command in [Check the GPU by hand](#check-the-gpu-by-hand), and
  `groups`, `ls -l /dev/kfd`, `lspci -k | grep -EA3 'VGA|3D|Display'`.
