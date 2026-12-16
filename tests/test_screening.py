"""The screening's pure parts (screening/assets.py, screening/dataset.py), its dataset world and
its dependency rules. No ROS, numpy, ultralytics or Gazebo."""
import math
import os
import random
import xml.etree.ElementTree as ET

import pytest
import yaml

import make_warehouse
from screening import assets as geo
from screening import dataset
from screening import screen
from survey_patrol.survey import intrinsics

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TRUTH = os.path.join(REPO, "src", "survey_patrol_bringup", "maps", "warehouse_assets.yaml")


def close(a, b, tol=1e-6):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_quaternion_turns_like_yaw_and_pitch():
    assert close(geo.rotate(geo.quaternion_rpy(0, 0, math.pi / 2), (1, 0, 0)), (0, 1, 0))
    # pitch > 0 looks down (ROS and Gazebo: about y, x towards -z)
    assert close(geo.rotate(geo.quaternion_rpy(0, math.pi / 2, 0), (1, 0, 0)), (0, 0, -1))


def test_picture_point_to_map():
    k = intrinsics(1920, 1080, 1.204)
    assert abs(k[0] - 1397.2) < 0.1          # the IMX214's focal length in pixels
    level = geo.quaternion_rpy(0, 0, 0)
    # the centre of the picture, 5 m away: straight ahead of the camera
    assert close(geo.to_map(960, 540, 5.0, k, (1, 2, 2), level), (6, 2, 2))
    # left of the centre is +y, above is +z (Gazebo's camera: x forward, y left, z up)
    x, y, z = geo.to_map(960 - k[0] * 0.2, 540 - k[1] * 0.1, 5.0, k, (0, 0, 0), level)
    assert close((x, y, z), (5, 1, 0.5))
    # the camera turned to face north
    assert close(geo.to_map(960, 540, 3.0, k, (0, 0, 0), geo.quaternion_rpy(0, 0, math.pi / 2)),
                 (0, 3, 0))


def test_depth_of_a_box_prefers_the_object_over_the_wall_behind():
    k, k_d = intrinsics(1920, 1080, 1.204), intrinsics(640, 480, 1.274)
    depth = [[9.0] * 640 for _ in range(480)]            # a wall at 9 m
    for v in range(200, 280):
        for u in range(280, 360):
            depth[v][u] = 4.0                            # the object at 4 m, in the middle
    # the object's box in the colour picture: the same view directions as the patch above
    fx_d = k_d[0]
    u0, u1 = 960 + (280 - 320) * k[0] / fx_d, 960 + (360 - 320) * k[0] / fx_d
    v0, v1 = 540 + (200 - 240) * k[0] / fx_d, 540 + (280 - 240) * k[0] / fx_d
    assert geo.depth_at(depth, (u0, v0, u1, v1), k, k_d, (640, 480)) == 4.0
    nothing = [[float("inf")] * 640 for _ in range(480)]
    assert geo.depth_at(nothing, (u0, v0, u1, v1), k, k_d, (640, 480)) is None


def test_map_to_warehouse_through_the_dock():
    assert close(geo.map_to_warehouse((1.0, 2.0, 0.5), (3.0, 10.0, 0.0)), (4.0, 12.0, 0.5))
    assert close(geo.map_to_warehouse((1.0, 0.0), (3.0, 10.0, 90.0)), (3.0, 11.0))


def det(cls, x, y, conf=0.9, size=0.5):
    return {"class": cls, "at": (x, y, 1.0), "conf": conf, "size": size}


def test_merge_joins_views_and_keeps_neighbours_apart():
    views = [det("panel", 0.0, 0.0), det("panel", 0.2, 0.1), det("panel", 0.0, 1.2),
             det("panel", 0.1, 1.3), det("pump", 0.1, 0.0), det("pump", 5, 5)]
    merged = geo.merge(views, radius=0.7, min_views=2)
    # two panels 1.2 m apart stay two; a pump at the panel is not a panel; one view is dropped
    assert sorted((a["class"], a["views"]) for a in merged) == [("panel", 2), ("panel", 2)]


def test_merge_radius_grows_with_a_large_object():
    views = [det("compressor", 0, 0, size=2.5), det("compressor", 1.3, 0, conf=0.8, size=2.5)]
    assert len(geo.merge(views, radius=0.7, min_views=1)) == 1


def test_names_faults_and_score():
    with open(TRUTH) as handle:
        truth = yaml.safe_load(handle)
    found = [{"class": "pump", "at_wh": (30.6, 21.0)}, {"class": "pump", "at_wh": (29.6, 16.3)},
             {"class": "valve", "at_wh": (10.0, 10.0)}]
    named = geo.name_assets(found, truth["classes"])
    assert [a["id"] for a in named] == ["pump_1", "pump_2", "valve_1"]   # pumps by x
    faults = [{"class": "pump", "at": [30.8, 21.4], "suspect": "oil", "close_up": "cleared"},
              {"class": "motor", "at": [38.0, 27.0], "suspect": "hot", "close_up": "confirmed"}]
    unmatched = geo.apply_faults(named, faults)
    assert [f["class"] for f in unmatched] == ["motor"]
    assert named[1]["suspect"] == "oil" and "suspect" not in named[0]
    s = geo.score(named, truth["assets"])
    assert sorted(t for _, t, _ in s["matches"]) == ["P1", "P2"]
    assert s["false"] == ["valve_1"]
    assert abs(s["precision"] - 2 / 3) < 1e-9 and abs(s["recall"] - 2 / 18) < 1e-9


def test_gazebo_boxes_become_yolo_labels():
    csv = ("label,x_center,y_center,width,height\n"
           "1,640,360,128,72\n"        # pump, in the middle
           "7,1270,700,40,60\n"        # extinguisher, cut by the corner
           "3,100,100,4,30\n"          # too thin
           "0,50,50,40,40\n")          # not a class (label 0)
    lines = dataset.yolo_labels(csv, 1280, 720, 7)
    assert lines[0] == "0 0.500000 0.500000 0.100000 0.100000"
    cls, xc, yc, w, h = lines[1].split()
    assert cls == "6" and abs(float(xc) + float(w) / 2 - 1.0) < 1e-6
    assert len(lines) == 2


def test_camera_poses_are_free_and_repeatable():
    lay = make_warehouse.Layout(make_warehouse.load_spec())
    boxes = dataset.solids(lay)
    assets = [{"at": a["at"]} for a in yaml.safe_load(open(TRUTH))["assets"]]
    first = dataset.sample_poses(50, assets, boxes, (lay.w, lay.h), random.Random(3))
    again = dataset.sample_poses(50, assets, boxes, (lay.w, lay.h), random.Random(3))
    assert first == again and len(first) == 50
    for x, y, z, *_ in first:
        assert dataset.free((x, y, z), boxes, (lay.w, lay.h))
    assert not dataset.free((8.0, 20.0, 2.0), boxes, (lay.w, lay.h))    # inside a wall
    assert not dataset.free((30.8, 16.4, 0.5), boxes, (lay.w, lay.h))   # inside pump P1


def test_pose_request_is_gazebo_text():
    text = dataset.pose_request("dataset_camera", (1, 2, 3, 0, 0, 0))
    assert text.startswith('name: "dataset_camera", position: {x: 1.0000, y: 2.0000, z: 3.0000}')
    assert "w: 1.000000" in text


def test_dataset_tool_subscribes_so_gazebo_renders(monkeypatch, tmp_path):
    """Gazebo renders a camera only while something subscribes to it: saving pictures does not
    count (gz-sim Sensors.cc, HasConnections). Without a subscriber the first real run saved
    no picture. The tool must listen to the camera's topic, the one in the dataset world."""
    started = []

    class Proc:
        pid = 1

        def __init__(self, cmd, **kw):
            started.append(cmd)

    monkeypatch.setattr(dataset.subprocess, "Popen", Proc)
    dataset.Gazebo("world.sdf", "w", str(tmp_path), make_warehouse.DATASET_TOPIC)
    assert started[0][:3] == ["gz", "sim", "-s"]
    assert started[1] == ["gz", "topic", "-e", "-t", make_warehouse.DATASET_TOPIC]
    world = ET.parse(make_warehouse.OUTPUTS["dataset_sdf"]).getroot()
    assert world.find("world/model/link/sensor/topic").text == make_warehouse.DATASET_TOPIC


class FakeGazebo:
    """Gazebo for capture(): every check of the folder shows one more picture."""

    def __init__(self, reply, renders=True):
        self.reply, self.renders, self.n = reply, renders, 4

    def set_pose(self, request):
        return self.reply

    def frames(self):
        if self.renders:
            self.n += 1
        return list(range(self.n))

    def alive(self):
        return True


def test_capture_uses_the_picture_when_the_reply_is_lost():
    """Real run: Gazebo made the move, but its reply was lost ("Host unreachable" in
    gazebo.log). The picture and its boxes are from one frame, so it is used."""
    assert dataset.capture(FakeGazebo(reply=False), "req") == (6, False)
    assert dataset.capture(FakeGazebo(reply=True), "req") == (6, True)


def test_capture_gives_none_when_the_camera_stalls():
    """No new picture: main() starts Gazebo again (at most MAX_RESTARTS times)."""
    n, moved = dataset.capture(FakeGazebo(reply=True, renders=False), "req", timeout=0.2)
    assert n is None and moved
    assert dataset.MAX_RESTARTS >= 1


def test_dataset_world_labels_every_asset():
    world = ET.parse(make_warehouse.OUTPUTS["dataset_sdf"]).getroot().find("world")
    assert world.get("name") == make_warehouse.DATASET_WORLD
    spec = make_warehouse.load_spec()
    models = {m.get("name"): m for m in world.findall("model")}
    for asset in spec["assets"]:
        label = models[f"asset_{asset['id']}"].find("plugin/label").text
        assert int(label) == spec["classes"].index(asset["class"]) + 1
    camera = models[make_warehouse.DATASET_CAMERA].find("link/sensor")
    assert camera.get("type") == "boundingbox_camera"
    assert camera.find("camera/box_type").text == "visible_2d"
    assert float(camera.find("camera/horizontal_fov").text) == 1.204   # the survey camera's
    systems = {p.get("filename") for p in world.findall("plugin")}
    assert {"gz-sim-user-commands-system", "gz-sim-sensors-system"} <= systems
    # the survey world is not changed by it: no labels there
    assert "label-system" not in open(make_warehouse.OUTPUTS["sdf"]).read()


def requirement_names(name):
    out = []
    for line in open(os.path.join(REPO, name)):
        line = line.split("#")[0].strip()
        if line:
            assert "==" in line, f"{name}: {line!r} is not pinned with =="
            out.append(line.split("==")[0].lower())
    return out


@pytest.mark.parametrize("name", ["requirements.txt", "requirements-dev.txt",
                                  "requirements-rocm.txt"])
def test_requirements_pinned_and_never_what_ros_is_built_with(name):
    excluded = {line.strip() for line in open(os.path.join(REPO, "requirements-exclude.txt"))
                if line.strip() and not line.startswith("#")}
    assert {"numpy", "opencv-python", "setuptools"} <= excluded
    for package in requirement_names(name):
        assert package not in excluded and not package.startswith(("numpy", "opencv"))


def test_setup_installs_with_pinned_uv_and_excludes():
    text = open(os.path.join(REPO, "scripts", "setup.sh")).read()
    assert "--excludes requirements-exclude.txt" in text
    assert '--torch-backend "$1"' in text and "venv_install cpu" in text   # CPU failsafe
    assert "echo auto" in text   # default: uv finds the GPU (ROCm, CUDA), else CPU
    assert "UV_VERSION=" in text and "sha256sum -c" in text


def test_cpu_build_with_an_amd_gpu_is_reported():
    """Real run: ROCm GPU present, but setup installed torch +cpu and doctor said "ok". Setup and
    doctor must warn and name the fix; setup keeps the asked build, so a fallback is retried."""
    setup = open(os.path.join(REPO, "scripts", "setup.sh")).read()
    doctor = open(os.path.join(REPO, "scripts", "doctor.sh")).read()
    assert 'echo "$asked" > .venv/torch-backend' in setup
    assert "ROCM_BACKEND=rocm7.2" in setup
    for text in (setup, doctor):
        assert "rocm_agent_enumerator" in text and "TORCH_BACKEND=rocm7.2" in text.replace(
            "$ROCM_BACKEND", "rocm7.2")
        assert "/sys/class/kfd/kfd/topology" in text   # the GPU without ROCm installed


def test_rocm_build_uses_its_own_torch_pin():
    """PyTorch's ROCm index has no torch 2.15.0 for Python 3.14 (real PC, 2026-12-07): a ROCm
    build installs with requirements-rocm.txt as uv overrides; auto picks ROCm on an AMD GPU."""
    setup = open(os.path.join(REPO, "scripts", "setup.sh")).read()
    assert "rocm*) rocm=(--overrides requirements-rocm.txt)" in setup
    assert 'TORCH_BACKEND=$ROCM_BACKEND' in setup
    lines = open(os.path.join(REPO, "requirements-rocm.txt")).read().splitlines()
    pins = dict(line.split("==") for line in lines if line.strip() and not line.startswith("#"))
    assert set(pins) == {"torch", "torchvision"}
    assert pins["torch"] == "2.14.1"


def test_weights_lock_has_the_base_weights():
    import weights
    names = [name for name, _, _ in weights.entries()]
    assert "yolo26n.pt" in names and "Ultralytics/Arial.ttf" in names


class FakeTorch:
    """A stand-in for torch: a GPU that is missing, broken or working."""

    def __init__(self, gpu="works", hip="7.2.1"):
        import types
        self.__version__ = "2.15.0+rocm7.2" if hip else "2.15.0+cpu"
        self.version = types.SimpleNamespace(hip=hip, cuda=None)
        state = gpu

        class Cuda:
            @staticmethod
            def is_available():
                return state != "missing"

            @staticmethod
            def get_device_name(index):
                return "AMD Radeon RX 7900 XTX"
        self.cuda = Cuda()
        self.gpu = gpu

    def ones(self, *shape, device):
        if self.gpu == "broken":
            raise RuntimeError("HIP error: invalid device function\nmore")
        return _Tensor()


class _Tensor:
    def __matmul__(self, other):
        return self

    def sum(self):
        return self

    def item(self):
        return 1.0


@pytest.mark.parametrize("gpu, want, device, says", [
    ("works", "auto", "0", "GPU 0: AMD Radeon RX 7900 XTX (ROCm 7.2.1)"),
    ("works", "cpu", "cpu", "asked"),
    ("missing", "auto", "cpu", "sees no usable GPU"),
    ("broken", "auto", "cpu", "the GPU test failed (ROCm 7.2.1): HIP error: invalid device"),
])
def test_device_is_the_gpu_only_when_it_works(monkeypatch, gpu, want, device, says):
    import sys
    from screening import common
    monkeypatch.setitem(sys.modules, "torch", FakeTorch(gpu))
    got, why = common.pick_device(want)
    assert got == device and says in why


def test_training_falls_back_to_the_cpu_when_the_gpu_fails(monkeypatch, tmp_path, capsys):
    """The failsafe: training that fails on the GPU starts again on the CPU."""
    import sys
    import types
    from screening import common, train
    devices = []

    class YOLO:
        def __init__(self, path):
            pass

        def train(self, device, **kw):
            devices.append(device)
            if device != "cpu":
                raise RuntimeError("HIP out of memory")
            best = tmp_path / "train" / "run" / "weights"
            best.mkdir(parents=True)
            (best / "best.pt").write_text("model")

        def val(self, device, **kw):
            devices.append(f"val:{device}")
            box = types.SimpleNamespace(mp=0.9, mr=0.9, map50=0.95)
            return types.SimpleNamespace(box=box)

    monkeypatch.setitem(sys.modules, "torch", FakeTorch("works"))
    monkeypatch.setitem(sys.modules, "ultralytics", types.SimpleNamespace(YOLO=YOLO))
    data, weights = tmp_path / "data.yaml", tmp_path / "yolo26n.pt"
    data.write_text("x")
    weights.write_text("x")
    monkeypatch.setattr(common, "BASE_WEIGHTS", str(weights))
    monkeypatch.setattr(common, "TRAIN_RUNS", str(tmp_path / "train"))
    monkeypatch.setattr(common, "DETECTOR", str(tmp_path / "detector.pt"))
    monkeypatch.setattr(common, "quiet_ultralytics", lambda: None)
    assert train.main(["--data", str(data), "--seed", "1"]) == 0
    assert devices == ["0", "cpu", "val:cpu"]
    assert "training again on the CPU" in capsys.readouterr().err
    assert (tmp_path / "detector.pt").read_text() == "model"


def test_asset_list_writes_with_numpy_numbers():
    """Real run: rclpy's CameraInfo.k is a numpy array, so positions were np.float64 and
    yaml.safe_dump stopped ("cannot represent an object"). The list must be plain Python."""
    np = pytest.importorskip("numpy")

    class Info:
        k = np.array([1397.2, 0, 960.0, 0, 1397.2, 540.0, 0, 0, 1])

    assert all(type(v) is float for v in screen.k_of(Info()))
    found = [{"id": "pump_1", "class": "pump", "at": np.array([27.94, 1.5, 0.4]),
              "at_wh": (np.float64(30.9), np.float64(11.5)), "views": np.int64(4),
              "conf": np.float32(0.91), "view": "assets/pump_1.jpg"}]
    out = screen.asset_list(found, "drone/map", (3.0, 10.0, 0.0), ["pump"])
    text = yaml.safe_dump(out, sort_keys=False, default_flow_style=None)
    assert yaml.safe_load(text)["assets"][0]["at_map"] == [27.94, 1.5, 0.4]


def test_pose_corrections_by_time_and_on_a_camera(tmp_path):
    # docs/PLAN.md phase 3: the picture's pose moved as the drone's keyframes were moved
    path = tmp_path / "corrections.csv"
    path.write_text("t,tx,ty,th,node\n"
                    "12.0,1.0,0.0,0.0,4\n"
                    "10.0,0.0,0.0,0.0,3\n")
    rows = geo.read_corrections(str(path))
    assert [r[0] for r in rows] == [10.0, 12.0]
    assert geo.correction_at(rows, 11.9) == (0.0, 0.0, 0.0)  # held from the node before
    assert geo.correction_at(rows, 30.0) == (1.0, 0.0, 0.0)
    assert geo.correction_at([], 11.0) is None
    old = tmp_path / "old.csv"                                 # a file from the keyframe matches
    old.write_text("t,tx,ty,th,rms,share,used\n"
                   "10.0,0.0,0.0,0.0,0.02,0.9,1\n13.0,5.0,5.0,0.0,0.30,0.2,0\n")
    assert len(geo.read_corrections(str(old))) == 1           # the unused one is left out
    position, q = geo.corrected_pose((1.0, 0.0, 2.0), (0.0, 0.0, 0.0, 1.0),
                                     (0.5, 0.0, math.pi / 2))
    assert close(position, (0.5, 1.0, 2.0))
    assert close(q, (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)))


def test_an_asset_seen_from_one_place_only_is_weak():
    one = [{"camera": (1.0, 1.0, 2.0)}, {"camera": (1.2, 1.0, 2.0)}]
    two = one + [{"camera": (2.5, 1.0, 2.0)}]
    assert geo.baseline(one) < 1.0 <= geo.baseline(two)
