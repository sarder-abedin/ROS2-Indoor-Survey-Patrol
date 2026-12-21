"""The screening (./run screen): the survey's pictures -> the asset list with map positions.

Reads the survey's recording (<run>/survey/bag, rosbag2 MCAP, with rosbag2_py), runs the trained
YOLO model (data/detector.pt) on each colour picture, and puts each detection on the map:
  the depth picture taken at the same place gives its distance, the camera's intrinsics give its
  direction, and the camera's pose (SLAM) puts it on the drone's map.
The views of one asset are merged (screening/assets.py). The fault table of scenario.yaml then
marks the suspects.

    ./run screen [RUN_FOLDER]     (default: the last run, ~/survey_logs/latest)

With the shared map (screening/shared_map.py, docs/PLAN.md option B): each picture's camera pose
is corrected (shared/corrections.csv), a detection behind a wall as the camera saw it is left out
(shared/voxels.npz), and an asset is kept only if two camera places at least --min-baseline apart
saw it. A false asset is worse than a missed one.

Writes into <run>/survey/:
  assets.yaml   the asset list: id, class, position on the map and in the warehouse, views,
                suspect (from the fault table); the input of the rover's dispatch (step 6)
  assets/       the best picture of each asset, with its box
  screening.txt the score: precision and recall against the true assets
  views.csv     one line per detection: camera, correction, class, point, status, asset

Only the score reads the true assets (maps/warehouse_assets.yaml); the list never does. A real
site (SURVEY_MODE=real, sites/<site>/site.yaml) has no true assets: no score, and the assets to
visit come from its inspection requests.
"""

import argparse
import math
import os
import shutil
import sys
import time

import yaml

if __package__ in (None, ""):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from screening import assets as geo  # noqa: E402
from screening import common  # noqa: E402
from screening import shared  # noqa: E402

NS = "drone"
TOPICS = {f"/{NS}/survey/{t}": t for t in ("image", "depth", "camera_pose", "camera_info",
                                           "depth_info")}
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


def detect(pictures, model, args, np, cv2, geometry=None):
    """Every detection with its map point. Pictures in batches, so YOLO runs fast.

    geometry (docs/PLAN.md phase 3, from the shared map; None or {} without one):
      corrections  the drone's pose corrections by time (shared/corrections.csv): each picture's
                   camera pose is moved by the correction at its time
      occupied, voxel_m  the occupied voxels: a detection whose line from the camera crosses one
                   (more than 0.3 m from both ends) is behind something: status "hidden"
    Each detection has status "ok" or "hidden"; only "ok" ones are merged."""
    geometry = geometry or {}
    corrections = geometry.get("corrections") or []
    occupied, voxel_m = geometry.get("occupied"), geometry.get("voxel_m", 0.1)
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
            stamp_msg = pic["camera_pose"].header.stamp
            stamp = stamp_msg.sec + stamp_msg.nanosec * 1e-9
            pose = pic["camera_pose"].pose
            position = (pose.position.x, pose.position.y, pose.position.z)
            q = pose.orientation
            quat = (q.x, q.y, q.z, q.w)
            motion = geo.correction_at(corrections, stamp)
            if motion is not None:
                position, quat = geo.corrected_pose(position, quat, motion)
            for box, cls, conf in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                                      result.boxes.conf.tolist()):
                dist = geo.depth_at(depth, box, k, k_d, (d.width, d.height))
                if dist is None or dist > args.max_range:
                    continue
                u, v = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
                at = geo.to_map(u, v, dist, k, position, quat)
                status = "ok"
                if occupied is not None and shared.hidden(position, at, occupied, voxel_m):
                    status = "hidden"
                out.append({"class": model.names[int(cls)], "conf": float(conf), "at": at,
                            "size": geo.width_m(box, dist, k), "picture": start + index,
                            "box": [round(b, 1) for b in box], "distance": dist,
                            "camera": position, "stamp": stamp, "correction": motion,
                            "status": status})
    return out


def load_geometry(survey, np):
    """The shared map's corrections and voxels (screening/shared_map.py), or {} without them."""
    folder = os.path.join(survey, "shared")
    geometry = {"corrections": geo.read_corrections(os.path.join(folder, "corrections.csv"))}
    voxels = os.path.join(folder, "voxels.npz")
    if os.path.isfile(voxels):
        data = np.load(voxels)
        geometry["occupied"] = set(map(tuple, data["keys"].tolist()))
        geometry["voxel_m"] = float(data["voxel_m"])
    return geometry


def write_views(detections, path):
    """views.csv: one line per detection (docs/PLAN.md phase 0): when, where the camera was, the
    pose correction used, what was seen, where it was put, and what became of it."""
    with open(path, "w") as handle:
        handle.write("picture,t,cam_x,cam_y,cam_z,corr_x,corr_y,corr_deg,class,conf,distance,"
                     "x,y,z,status,asset\n")
        for det in detections:
            cx, cy, cz = det["camera"]
            corr = det["correction"] or (0.0, 0.0, 0.0)
            handle.write(f"{det['picture']},{det['stamp']:.3f},{cx:.3f},{cy:.3f},{cz:.3f},"
                         f"{corr[0]:.3f},{corr[1]:.3f},{math.degrees(corr[2]):.2f},"
                         f"{det['class']},{det['conf']:.3f},{det['distance']:.3f},"
                         f"{det['at'][0]:.3f},{det['at'][1]:.3f},{det['at'][2]:.3f},"
                         f"{det['status']},{det.get('asset', '')}\n")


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


def real_summary(assets, unmatched):
    """The screening's text for a real site: what was found and what the rover will visit. There
    are no true assets to score against."""
    todo = [a for a in assets if a.get("suspect")]
    lines = [f"found {len(assets)} assets (a real site: no true assets, so no score)",
             f"to visit: {len(todo)} (the site's inspection requests that matched an asset)"]
    lines += [f"  {a['id']:16} {a['suspect']}" for a in todo]
    for request in unmatched:
        lines.append(f"inspection request: no {request['class']} found near {request['at']} "
                     f"({request['suspect']}): the rover cannot visit it")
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
    parser.add_argument("--min-baseline", type=float, default=1.0,
                        help="an asset is kept only if camera places this far apart (m) saw it")
    args = parser.parse_args(argv)
    survey = os.path.join(os.path.realpath(args.run), "survey")
    bag = os.path.join(survey, "bag")
    common.need_file(os.path.join(bag, "metadata.yaml"),
                     "No closed survey recording there. Run a survey first: ./run")
    common.need_file(args.model, "Train the detector first: ./run dataset, then ./run train")

    settings = common.settings(os.path.realpath(args.run))
    drone = settings["fleet"]["drone"]
    dock = (drone.x, drone.y, drone.heading_deg)
    with open(settings["files"]["assets"]) as handle:
        truth = yaml.safe_load(handle)
    classes = truth["classes"]   # the class names only (they are also in the model)

    common.quiet_ultralytics()
    import cv2
    import numpy as np
    from ultralytics import YOLO

    start = time.time()
    geometry = load_geometry(survey, np)
    pictures = read_pictures(bag)
    print(f"screen: {len(pictures)} pictures in {bag}")
    model = YOLO(args.model)
    args.device, why = common.pick_device(args.device)
    print(f"screen: YOLO on {why}")
    try:
        detections = detect(pictures, model, args, np, cv2, geometry)
    except Exception as exc:
        if args.device == "cpu":
            raise
        print(f"screen: the GPU failed ({type(exc).__name__}: {exc}); again on the CPU",
              file=sys.stderr)
        args.device = "cpu"
        detections = detect(pictures, YOLO(args.model), args, np, cv2, geometry)
    print(f"screen: {len(detections)} detections with a depth, {time.time() - start:.0f} s")
    hidden = sum(d["status"] == "hidden" for d in detections)
    print(f"screen: shared map: {len(geometry['corrections'])} pose corrections, "
          f"{'voxels' if 'occupied' in geometry else 'NO voxels'}; {hidden} detections behind "
          "something (left out)")
    merged = geo.merge([d for d in detections if d["status"] == "ok"], radius=args.merge_m,
                       min_views=args.min_views)
    weak = [a for a in merged if geo.baseline(a["members"]) < args.min_baseline]
    for asset in weak:
        for det in asset["members"]:
            det["status"] = "one place"
    merged = [a for a in merged if a not in weak]
    print(f"screen: {len(weak)} assets left out: seen from one place only (camera places less "
          f"than {args.min_baseline:g} m apart)")
    for a in merged:
        a["at_wh"] = geo.map_to_warehouse(a["at"], dock)
    merged = geo.name_assets(merged, classes)
    for asset in merged:
        for det in asset["members"]:
            det["asset"] = asset["id"]
    write_views(detections, os.path.join(survey, "views.csv"))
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
    if truth.get("assets") is not None:
        lines = report([dict(a, at_wh=a["at"]) for a in out["assets"]], truth, unmatched)
    else:   # a real site (SURVEY_MODE=real): no true assets, so no score
        lines = real_summary(out["assets"], unmatched)
    with open(os.path.join(survey, "screening.txt"), "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print("")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
