"""The screening (./run screen): the survey's pictures -> the asset list with map positions.

Reads the survey's recording (<run>/survey/bag, rosbag2 MCAP, with rosbag2_py), runs the trained
YOLO model (data/detector.pt) on each colour picture, and puts each detection on the map:
  the depth picture taken at the same place gives its distance, the camera's intrinsics give its
  direction, and the camera's pose (SLAM) puts it on the drone's map.
The views of one asset are merged (screening/assets.py). The fault table of scenario.yaml then
marks the suspects.

    ./run screen [RUN_FOLDER]     (default: the last run, ~/survey_logs/latest)

Writes into <run>/survey/:
  assets.yaml   the asset list: id, class, position on the map and in the warehouse, views,
                suspect (from the fault table); the input of the rover's dispatch (step 6)
  assets/       the best picture of each asset, with its box
  screening.txt the score: precision and recall against the true assets

Only the score reads the true assets (maps/warehouse_assets.yaml); the list never does.
"""

import argparse
import os
import shutil
import sys
import time

import yaml

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import assets as geo  # noqa: E402
from screening import common  # noqa: E402

NS = "drone"
TOPICS = {f"/{NS}/survey/{t}": t for t in ("image", "depth", "camera_pose", "camera_info",
                                           "depth_info")}
TRUTH = os.path.join(common.BRINGUP, "maps", "warehouse_assets.yaml")
PASS = 0.8   # precision and recall the step's test asks for


def read_pictures(bag):
    """The recorded pictures: [{image, depth, camera_pose, camera_info, depth_info}], one per
    stamp (survey_camera.py gives all five of a picture the same stamp)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()
             if t.name in TOPICS}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    groups = {}
    while reader.has_next():
        item = reader.read_next()
        topic, data = item[0], item[1]
        msg = deserialize_message(data, types[topic])
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        groups.setdefault(stamp, {})[TOPICS[topic]] = msg
    return [groups[s] for s in sorted(groups) if len(groups[s]) == len(TOPICS)]


def k_of(info):
    """(fx, fy, cx, cy) from a CameraInfo, as Python floats: rclpy gives k as a numpy array, and
    its numbers would reach assets.yaml, which yaml.safe_dump cannot write (real run)."""
    return float(info.k[0]), float(info.k[4]), float(info.k[2]), float(info.k[5])


def detect(pictures, model, args, np, cv2):
    """Every detection with its map point. Pictures in batches, so YOLO runs fast."""
    out, batch = [], 8
    for start in range(0, len(pictures), batch):
        group = pictures[start:start + batch]
        images = [cv2.imdecode(np.frombuffer(bytes(p["image"].data), np.uint8), cv2.IMREAD_COLOR)
                  for p in group]
        results = model.predict(images, imgsz=args.imgsz, conf=args.conf, device=args.device,
                                verbose=False)
        for index, (pic, image, result) in enumerate(zip(group, images, results)):
            if result.boxes is None or not len(result.boxes):
                continue
            d = pic["depth"]
            depth = np.frombuffer(bytes(d.data), np.float32).reshape(d.height, d.step // 4)
            k, k_d = k_of(pic["camera_info"]), k_of(pic["depth_info"])
            pose = pic["camera_pose"].pose
            position = (pose.position.x, pose.position.y, pose.position.z)
            q = pose.orientation
            for box, cls, conf in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                                      result.boxes.conf.tolist()):
                dist = geo.depth_at(depth, box, k, k_d, (d.width, d.height))
                if dist is None or dist > args.max_range:
                    continue
                u, v = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
                out.append({"class": model.names[int(cls)], "conf": float(conf),
                            "at": geo.to_map(u, v, dist, k, position, (q.x, q.y, q.z, q.w)),
                            "size": geo.width_m(box, dist, k), "picture": start + index,
                            "box": [round(b, 1) for b in box], "distance": dist})
    return out


def save_views(assets, pictures, folder, np, cv2):
    shutil.rmtree(folder, ignore_errors=True)   # the views of an earlier screening
    os.makedirs(folder)
    for asset in assets:
        best = asset["best"]
        image = cv2.imdecode(np.frombuffer(bytes(pictures[best["picture"]]["image"].data),
                                           np.uint8), cv2.IMREAD_COLOR)
        x0, y0, x1, y1 = (int(v) for v in best["box"])
        cv2.rectangle(image, (x0, y0), (x1, y1), (0, 255, 0), 3)
        cv2.putText(image, asset["id"], (x0, max(25, y0 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (0, 255, 0), 2)
        asset["view"] = f"assets/{asset['id']}.jpg"
        cv2.imwrite(os.path.join(folder, f"{asset['id']}.jpg"), image)


def asset_list(assets, frame, dock, classes):
    """The asset list as plain Python types (float(), int()): yaml.safe_dump writes no numpy."""
    out = []
    for a in assets:
        entry = {"id": a["id"], "class": a["class"],
                 "at_map": [round(float(v), 2) for v in a["at"]],
                 "at": [round(float(v), 2) for v in a["at_wh"][:2]],
                 "views": int(a["views"]), "confidence": round(float(a["conf"]), 2),
                 "view": a["view"]}
        if "suspect" in a:
            entry["suspect"] = a["suspect"]
            entry["close_up"] = a["close_up"]
        out.append(entry)
    return {"frame": frame,
            "map_to_warehouse": {"dock": [float(v) for v in dock[:2]],
                                 "heading_deg": float(dock[2])},
            "classes": classes, "assets": out}


def report(found, truth, unmatched_faults):
    """The score's text: precision, recall, every match, false detection and miss."""
    s = geo.score(found, truth["assets"])
    by_id = {a["id"]: a for a in truth["assets"]}
    lines = [f"found {len(found)} assets; the warehouse has {len(truth['assets'])}",
             f"precision {s['precision']:.2f} ({len(s['matches'])} of {len(found)} found are "
             "real assets)",
             f"recall    {s['recall']:.2f} ({len(s['matches'])} of {len(truth['assets'])} real "
             "assets found)", "", "matched (found -> true, distance to its box):"]
    lines += [f"  {f:16} -> {t:4} {by_id[t]['name']:22} {d:.2f} m" for f, t, d in s["matches"]]
    lines += ["false (found, but no such asset there):"]
    lines += [f"  {f}" for f in s["false"]] or ["  none"]
    lines += ["missed (real, not found):"]
    lines += [f"  {t:4} {by_id[t]['name']:22} at {by_id[t]['at'][:2]}" for t in s["missed"]]
    if not s["missed"]:
        lines.append("  none")
    for fault in unmatched_faults:
        lines.append(f"fault table: no {fault['class']} found near {fault['at']} "
                     f"({fault['suspect']}): it cannot be checked")
    ok = s["precision"] >= PASS and s["recall"] >= PASS
    lines += ["", f"{'PASS' if ok else 'NOT YET'}: precision and recall must both be at least "
              f"{PASS:.1f}"]
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", nargs="?", default=os.path.join(common.LOGS, "latest"),
                        help="the run's folder (default: ~/survey_logs/latest)")
    parser.add_argument("--model", default=common.DETECTOR)
    parser.add_argument("--conf", type=float, default=0.5, help="YOLO's confidence threshold")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--device", default="auto", help="auto (GPU if it works), cpu, 0")
    parser.add_argument("--max-range", type=float, default=12.0,
                        help="detections farther than this (metres) are not used")
    parser.add_argument("--merge-m", type=float, default=0.7)
    parser.add_argument("--min-views", type=int, default=2)
    args = parser.parse_args(argv)
    survey = os.path.join(os.path.realpath(args.run), "survey")
    bag = os.path.join(survey, "bag")
    common.need_file(os.path.join(bag, "metadata.yaml"),
                     "No closed survey recording there. Run a survey first: ./run")
    common.need_file(args.model, "Train the detector first: ./run dataset, then ./run train")

    settings = common.settings()
    drone = settings["fleet"]["drone"]
    dock = (drone.x, drone.y, drone.heading_deg)
    with open(TRUTH) as handle:
        truth = yaml.safe_load(handle)
    classes = truth["classes"]   # the class names only (they are also in the model)

    common.quiet_ultralytics()
    import cv2
    import numpy as np
    from ultralytics import YOLO

    start = time.time()
    pictures = read_pictures(bag)
    print(f"screen: {len(pictures)} pictures in {bag}")
    model = YOLO(args.model)
    args.device, why = common.pick_device(args.device)
    print(f"screen: YOLO on {why}")
    try:
        detections = detect(pictures, model, args, np, cv2)
    except Exception as exc:
        if args.device == "cpu":
            raise
        print(f"screen: the GPU failed ({type(exc).__name__}: {exc}); again on the CPU",
              file=sys.stderr)
        args.device = "cpu"
        detections = detect(pictures, YOLO(args.model), args, np, cv2)
    print(f"screen: {len(detections)} detections with a depth, {time.time() - start:.0f} s")
    merged = geo.merge(detections, radius=args.merge_m, min_views=args.min_views)
    for a in merged:
        a["at_wh"] = geo.map_to_warehouse(a["at"], dock)
    merged = geo.name_assets(merged, classes)
    unmatched = geo.apply_faults(merged, settings["faults"])
    save_views(merged, pictures, os.path.join(survey, "assets"), np, cv2)
    out = asset_list(merged, f"{NS}/map", dock, classes)
    with open(os.path.join(survey, "assets.yaml"), "w") as handle:
        handle.write("# The asset list of the screening (./run screen): positions from the "
                     "detector, never from the truth.\n# at_map: the drone's map (x, y, z); at: "
                     "the warehouse (x, y), through the drone's dock.\n")
        yaml.safe_dump(out, handle, sort_keys=False, default_flow_style=None)
    print(f"screen: {len(merged)} assets -> {os.path.join(survey, 'assets.yaml')}")
    for a in out["assets"]:
        note = f"  SUSPECT: {a['suspect']}" if "suspect" in a else ""
        print(f"  {a['id']:16} map ({a['at_map'][0]:6.2f}, {a['at_map'][1]:6.2f})  "
              f"warehouse ({a['at'][0]:5.1f}, {a['at'][1]:5.1f})  {a['views']:3} views{note}")
    lines = report([dict(a, at_wh=a["at"]) for a in out["assets"]], truth, unmatched)
    with open(os.path.join(survey, "screening.txt"), "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print("")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
