"""Trains the YOLO detector on the Gazebo pictures (./run train).

Starts from the base weights ./run setup downloaded (weights/yolo26n.pt, pinned in weights.lock:
YOLO26 nano, trained on COCO by Ultralytics) and learns the warehouse's asset classes from
data/dataset (./run dataset). Nothing is downloaded.

    ./run train [--epochs 30] [--imgsz 640] [--device cpu]

Keeps the best model as data/detector.pt; ultralytics' files are in data/train/. On a CPU this is
the slow step (see docs/DEPENDENCIES.md for a GPU).
"""

import argparse
import os
import shutil
import sys

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import common  # noqa: E402


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--epochs", type=int, default=30)
    parser.add_argument("--imgsz", type=int, default=640, help="YOLO's input size, pixels")
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="cpu", help="cpu, or 0 for the first GPU")
    parser.add_argument("--seed", type=int, help="default: scenario.yaml seeds.training")
    parser.add_argument("--data", default=os.path.join(common.DATASET, "data.yaml"))
    args = parser.parse_args(argv)
    common.need_file(args.data, "Make the training pictures first: ./run dataset")
    common.need_file(common.BASE_WEIGHTS, "Download the base weights: SETUP_STEPS=6 ./run setup")
    seed = args.seed if args.seed is not None else common.settings()["seeds"].get("training", 1)

    common.quiet_ultralytics()
    from ultralytics import YOLO

    model = YOLO(common.BASE_WEIGHTS)
    print(f"train: {args.epochs} epochs, input {args.imgsz} px, device {args.device}, "
          f"seed {seed}")
    model.train(data=args.data, epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                device=args.device, seed=seed, deterministic=True, workers=2,
                project=common.TRAIN_RUNS, name="run", exist_ok=True,
                plots=False,   # its plots need a font: not wanted, and not needed
                amp=False,     # ultralytics' AMP check on a GPU would download yolo26n.pt
                verbose=True)
    best = os.path.join(common.TRAIN_RUNS, "run", "weights", "best.pt")
    common.need_file(best, "Training ended without a model: see its output above.")
    shutil.copyfile(best, common.DETECTOR)
    metrics = YOLO(common.DETECTOR).val(data=args.data, imgsz=args.imgsz, device=args.device,
                                        plots=False, verbose=False,
                                        project=common.TRAIN_RUNS, name="val", exist_ok=True)
    print(f"train: done. The model: {common.DETECTOR}")
    print(f"train: on the validation pictures: precision {metrics.box.mp:.2f}, recall "
          f"{metrics.box.mr:.2f}, mAP50 {metrics.box.map50:.2f}")
    print("train: next: ./run screen (on the last survey)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
