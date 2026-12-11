"""The training pictures, from Gazebo (./run dataset).

Gazebo runs the dataset world (worlds/warehouse_dataset.sdf, made by make_warehouse.py): the same
warehouse, where each asset is its own model with its class as a label, and a free camera with
the survey camera's field of view. This tool moves the camera to random places (seeded,
scenario.yaml seeds.dataset) with Gazebo's set_pose service. For each picture Gazebo saves the
visible box of each labelled asset in it (gz-sensors' bounding-box camera): the labels come from
the simulator, which is allowed for training pictures only.

Most views look at an asset from 1.5 to 9 m, at the heights the drone flies; the rest look
anywhere (pictures with nothing to find). Places inside walls, racks or machines are skipped.

    ./run dataset [--count 1000] [--seed N]

Writes data/dataset/: images/{train,val}/*.jpg, labels/{train,val}/*.txt (YOLO format),
data.yaml (for training) and preview/*.jpg (the first pictures with their boxes drawn: look at
them). Takes about 10 minutes for 1000 pictures.
"""

import argparse
import math
import os
import random
import shutil
import signal
import subprocess
import sys
import time

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import common  # noqa: E402
from screening.assets import quaternion_rpy  # noqa: E402

MARGIN_M = 0.3          # the camera keeps this far from every solid
HEIGHTS_M = (0.8, 3.5)  # camera heights: the drone flies at 1 .. 4 m
VAL_SHARE = 0.15
MIN_BOX_PX = 8          # smaller boxes (a sliver at an edge, an asset far behind) are not labels
MAX_RESTARTS = 5         # ./run dataset starts a stalled Gazebo again at most this often


def solids(lay):
    """Every box the camera must not be in: walls, racks, machines (assets, pipes), clutter."""
    out = [s.box for s in lay.building + lay.machines + lay.clutter if s.collide]
    for rack in lay.spec["racks"]:
        x0, y0, x1, y1 = rack["rect"]
        out.append((x0, y0, 0.0, x1, y1, float(rack["height_m"])))
    return out


def free(point, boxes, size, margin=MARGIN_M):
    x, y, z = point
    if not (margin <= x <= size[0] - margin and margin <= y <= size[1] - margin):
        return False
    for b in boxes:
        if (b[0] - margin <= x <= b[3] + margin and b[1] - margin <= y <= b[4] + margin
                and b[2] - margin <= z <= b[5] + margin):
            return False
    return True


def sample_poses(count, assets, boxes, size, rng, target_share=0.8):
    """`count` camera poses (x, y, z, roll, pitch, yaw) in free space."""
    poses = []
    while len(poses) < count:
        z = rng.uniform(*HEIGHTS_M)
        if rng.random() < target_share:
            tx, ty, tz = rng.choice(assets)["at"]
            dist, bearing = rng.uniform(1.5, 9.0), rng.uniform(-math.pi, math.pi)
            x, y = tx + dist * math.cos(bearing), ty + dist * math.sin(bearing)
            yaw = math.atan2(ty - y, tx - x) + rng.uniform(-0.35, 0.35)
            pitch = -math.atan2(tz - z, math.hypot(tx - x, ty - y)) + rng.uniform(-0.12, 0.12)
        else:
            x, y = rng.uniform(0, size[0]), rng.uniform(0, size[1])
            yaw, pitch = rng.uniform(-math.pi, math.pi), rng.uniform(-0.15, 0.25)
        if free((x, y, z), boxes, size):
            poses.append((x, y, z, rng.uniform(-0.05, 0.05), pitch, yaw))
    return poses


def yolo_labels(csv_text, width, height, n_classes, min_px=MIN_BOX_PX):
    """Gazebo's boxes file (label, x_center, y_center, width, height in pixels; label = class
    index + 1) as YOLO label lines (class x_center y_center width height, 0..1)."""
    lines = []
    for row in csv_text.strip().splitlines()[1:]:
        label, xc, yc, w, h = (float(v) for v in row.split(","))
        cls = int(label) - 1
        x0, y0 = max(0.0, xc - w / 2), max(0.0, yc - h / 2)
        x1, y1 = min(float(width), xc + w / 2), min(float(height), yc + h / 2)
        if not 0 <= cls < n_classes or x1 - x0 < min_px or y1 - y0 < min_px:
            continue
        lines.append(f"{cls} {(x0 + x1) / 2 / width:.6f} {(y0 + y1) / 2 / height:.6f} "
                     f"{(x1 - x0) / width:.6f} {(y1 - y0) / height:.6f}")
    return lines


def pose_request(name, pose):
    x, y, z, roll, pitch, yaw = pose
    qx, qy, qz, qw = quaternion_rpy(roll, pitch, yaw)
    return (f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
            f"orientation: {{x: {qx:.6f}, y: {qy:.6f}, z: {qz:.6f}, w: {qw:.6f}}}")


class Gazebo:
    """The Gazebo server with the dataset world, in its own transport partition."""

    def __init__(self, world_file, world, workdir, topic):
        self.world = world
        self.raw = os.path.join(workdir, "gz_raw")
        self.env = dict(os.environ, GZ_PARTITION="survey_dataset",
                        GZ_SIM_RESOURCE_PATH=os.path.join(common.BRINGUP, "models"))
        # a restart starts the camera's picture numbers again at 0: no old pictures may stay
        shutil.rmtree(self.raw, ignore_errors=True)
        self.log = open(os.path.join(workdir, "gazebo.log"), "a")
        # -s: no window; -r: run at once. Like PX4 starts it (no --headless-rendering).
        self.proc = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "2", world_file],
                                     cwd=workdir, env=self.env, stdout=self.log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        # Gazebo renders the camera only while something subscribes to it (gz-sim's Sensors
        # system skips a camera without connections; saving pictures does not count). Found in
        # the first real run: Gazebo ran, but saved no picture. So listen to the boxes topic
        # (small messages) and throw them away.
        self.listener = subprocess.Popen(["gz", "topic", "-e", "-t", topic], env=self.env,
                                         stdout=subprocess.DEVNULL, stderr=self.log,
                                         start_new_session=True)

    def alive(self):
        return self.proc.poll() is None

    def service(self):
        return f"/world/{self.world}/set_pose"

    def wait_ready(self, timeout=120):
        end = time.time() + timeout
        while time.time() < end:
            if not self.alive():
                raise RuntimeError("Gazebo stopped (see gazebo.log)")
            listed = subprocess.run(["gz", "service", "-l"], env=self.env, capture_output=True,
                                    text=True, timeout=20).stdout
            if self.service() in listed.split() and self.frames():
                return
            time.sleep(1.0)
        if self.service() not in listed.split():
            raise RuntimeError(f"no {self.service()} service after {timeout} s (see gazebo.log)")
        raise RuntimeError(f"Gazebo saved no picture in {timeout} s: the camera does not render "
                           "(see gazebo.log)")

    def set_pose(self, request):
        done = subprocess.run(["gz", "service", "-s", self.service(), "--reqtype", "gz.msgs.Pose",
                               "--reptype", "gz.msgs.Boolean", "--timeout", "3000",
                               "--req", request], env=self.env, capture_output=True, text=True,
                              timeout=20)
        return done.returncode == 0 and "true" in done.stdout

    def frames(self):
        """The numbers of the saved pictures that have a boxes file."""
        try:
            names = os.listdir(os.path.join(self.raw, "boxes"))
        except FileNotFoundError:
            return []
        return sorted(int(n[6:-4]) for n in names if n.startswith("boxes_") and n.endswith(".csv"))

    def picture(self, n):
        return (os.path.join(self.raw, "images", f"image_{n:07d}.png"),
                os.path.join(self.raw, "boxes", f"boxes_{n:07d}.csv"))

    def drop_until(self, n):
        for m in self.frames():
            if m <= n:
                for path in self.picture(m):
                    if os.path.exists(path):
                        os.remove(path)

    def stop(self):
        if self.listener.poll() is None:
            os.killpg(self.listener.pid, signal.SIGKILL)
        if self.alive():
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
        self.log.close()


def capture(gz, request, timeout=15):
    """Move the camera, then return (number of a picture taken after the move, move confirmed).

    set_pose only queues the move: the picture being made may still be at the old place. So
    wait for three new pictures and take the middle one (the third proves it is written).
    The reply of set_pose can be lost although Gazebo made the move (found in a real run:
    "RecvSrvRequest() error sending response: Host unreachable" in gazebo.log, the asking
    `gz service` had stopped waiting). So a lost reply does not stop the capture: the picture
    and its boxes come from the same frame, so the labels are right in all cases; at worst the
    picture repeats the last place. The number is None only when no new picture comes."""
    before = max(gz.frames() or [-1])
    moved = gz.set_pose(request)
    end = time.time() + timeout
    while time.time() < end:
        new = [n for n in gz.frames() if n > before]
        if len(new) >= 3:
            return new[1], moved
        if not gz.alive():
            return None, moved
        time.sleep(0.05)
    return None, moved


def preview(cv2, image, lines, names, path):
    h, w = image.shape[:2]
    for line in lines:
        cls, xc, yc, bw, bh = line.split()
        x0, y0 = int((float(xc) - float(bw) / 2) * w), int((float(yc) - float(bh) / 2) * h)
        x1, y1 = int((float(xc) + float(bw) / 2) * w), int((float(yc) + float(bh) / 2) * h)
        cv2.rectangle(image, (x0, y0), (x1, y1), (0, 255, 0), 2)
        cv2.putText(image, names[int(cls)], (x0, max(15, y0 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 0), 2)
    cv2.imwrite(path, image)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--count", type=int, default=1000, help="pictures (default 1000)")
    parser.add_argument("--seed", type=int, help="default: scenario.yaml seeds.dataset")
    parser.add_argument("--out", default=common.DATASET)
    args = parser.parse_args(argv)
    import cv2   # the system's OpenCV (apt), seen by .venv

    mw = common.warehouse()
    settings = common.settings()
    paths = settings["files"]          # the chosen warehouse (scenario.yaml warehouse)
    lay = mw.Layout(mw.load_spec(paths["source"]))
    classes = list(lay.spec["classes"])
    truth = lay.spec   # its description: where the assets are, to aim the camera
    assets = [{"at": mw.center([p["box"] for p in a["parts"]])} for a in truth["assets"]]
    seed = args.seed if args.seed is not None else settings["seeds"].get("dataset", 1)
    rng = random.Random(seed)
    poses = sample_poses(args.count, assets, solids(lay), (lay.w, lay.h), rng)
    n_val = max(1, int(round(args.count * VAL_SHARE)))
    split = ["val" if i < n_val else "train" for i in range(args.count)]
    rng.shuffle(split)

    if os.path.isdir(args.out):
        shutil.rmtree(args.out)
    for part in ("images/train", "images/val", "labels/train", "labels/val", "preview", "work"):
        os.makedirs(os.path.join(args.out, part))
    mw.main(["--name", settings["warehouse"]])   # its world files (not kept in git)
    world_file = paths["dataset_sdf"]
    print(f"dataset: {args.count} pictures (seed {seed}), {n_val} for validation, "
          f"warehouse {settings['warehouse']}, into {args.out}")
    print("dataset: starting Gazebo with the dataset world (log: work/gazebo.log) ...")
    gz = Gazebo(world_file, mw.DATASET_WORLD, os.path.join(args.out, "work"), mw.DATASET_TOPIC)
    w, h = mw.DATASET_IMAGE
    counts, empty, unconfirmed, restarts, start = [0] * len(classes), 0, 0, 0, time.time()
    try:
        gz.wait_ready()
        print("dataset: Gazebo is up, taking pictures")
        for i, pose in enumerate(poses):
            n, moved = capture(gz, pose_request(mw.DATASET_CAMERA, pose))
            while n is None and restarts < MAX_RESTARTS:
                # no new picture: Gazebo stopped or its camera stalled. Start it again and
                # take this picture again (the pictures before it are already saved).
                restarts += 1
                print(f"dataset: picture {i}: no new picture from Gazebo; starting it again "
                      f"({restarts} of at most {MAX_RESTARTS})", file=sys.stderr)
                gz.stop()
                gz = Gazebo(world_file, mw.DATASET_WORLD, os.path.join(args.out, "work"),
                            mw.DATASET_TOPIC)
                gz.wait_ready()
                n, moved = capture(gz, pose_request(mw.DATASET_CAMERA, pose))
            if n is None:
                raise RuntimeError(f"picture {i}: Gazebo saved no new picture, also after "
                                   f"{restarts} restarts (see work/gazebo.log)")
            unconfirmed += not moved
            png, csv = gz.picture(n)
            image = cv2.imread(png)
            with open(csv) as handle:
                lines = yolo_labels(handle.read(), w, h, len(classes))
            gz.drop_until(n)
            name = f"{i:05d}"
            cv2.imwrite(os.path.join(args.out, "images", split[i], name + ".jpg"), image,
                        [cv2.IMWRITE_JPEG_QUALITY, 90])   # the survey's pictures are JPEG too
            with open(os.path.join(args.out, "labels", split[i], name + ".txt"), "w") as handle:
                handle.write("".join(line + "\n" for line in lines))
            for line in lines:
                counts[int(line.split()[0])] += 1
            empty += not lines
            if i < 12:
                preview(cv2, image, lines, classes,
                        os.path.join(args.out, "preview", name + ".jpg"))
            if (i + 1) % 50 == 0 or i + 1 == len(poses):
                print(f"dataset: {i + 1}/{len(poses)} pictures, {time.time() - start:.0f} s")
    finally:
        gz.stop()
    with open(os.path.join(args.out, "data.yaml"), "w") as handle:
        handle.write(f"# made by ./run dataset (seed {seed})\npath: {os.path.abspath(args.out)}\n"
                     "train: images/train\nval: images/val\nnames:\n"
                     + "".join(f"  {i}: {c}\n" for i, c in enumerate(classes)))
    shutil.rmtree(os.path.join(args.out, "work", "gz_raw"), ignore_errors=True)
    print("dataset: boxes per class: "
          + ", ".join(f"{c} {n}" for c, n in zip(classes, counts)))
    if unconfirmed or restarts:
        print(f"dataset: {unconfirmed} camera moves without a reply from Gazebo (their pictures "
              f"are used: the boxes match them), {restarts} Gazebo restarts")
    print(f"dataset: {empty} pictures show no asset (they teach what is NOT an asset)")
    print(f"dataset: done. Look at {os.path.join(args.out, 'preview')}: each asset must have a "
          "green box with its class. Next: ./run train")
    missing = [c for c, n in zip(classes, counts) if n < 20]
    if missing:
        print(f"dataset: WARNING: fewer than 20 boxes of {', '.join(missing)}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except RuntimeError as exc:
        print(f"dataset: STOPPED: {exc}", file=sys.stderr)
        sys.exit(1)
