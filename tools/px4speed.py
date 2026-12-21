#!/usr/bin/env python3
"""What PX4 was asked to fly and what it flew, from the drone's PX4 flight log (.ulg).

A diagnosis aid for docs/PLAN.md 0.5b, V1 (the drone flew at twice the speed Nav2 can ask for,
then hit a rack). Run it with the PX4 virtual environment, times in Gazebo seconds (as in
drone_truth.csv; PX4's log uses the same clock in the simulation):

    .venv-px4/bin/python tools/px4speed.py external/PX4-Autopilot FROM_S TO_S [STEP_S] \
        [--truth RUN/drone_truth.csv]

or with a .ulg file in place of the PX4 folder. It prints, every STEP_S (0.25 s):
  asked    the speed in PX4's setpoint (trajectory_setpoint: drone_pilot's velocity command)
  flown    PX4's own speed estimate (vehicle_local_position)
  EV step  the largest step of the position given to PX4 (the SLAM pose, vehicle_visual_odometry)
           between two of its samples in that time; at the speeds flown here a step is a few cm
  PX4-EV   the distance between PX4's position and the SLAM position
  resets   PX4's position resets (a reset moves PX4's position at once)
  age ms   how old the SLAM position was when PX4 got it (timestamp - timestamp_sample)
  ratio    PX4's test ratio of the SLAM position (estimator_innovation_test_ratios ev_hpos):
           above 1, PX4 refuses the sample and flies on its own estimate
  used     1 when PX4 fuses the SLAM position (estimator_status_flags cs_ev_pos)
  true     the true speed (simulation only, with --truth: drone_truth.csv, same clock)
  EV sd    the position error the SLAM sample says it has (sqrt of position_variance)
  innov    what PX4's EKF found between the SLAM sample and its own estimate (ev_hpos), and
  inn sd   how large it expected that to be (sqrt of its variance). PX4 moves its estimate by
           about (1 - (EV sd / inn sd)^2) of innov per sample: near 0, it hardly follows
Then the largest of each, and what they show.
"""
import glob
import math
import os
import sys

import numpy as np
from pyulog import ULog

TOPICS = ["trajectory_setpoint", "vehicle_local_position", "vehicle_visual_odometry",
          "vehicle_attitude", "estimator_innovation_test_ratios", "estimator_status_flags",
          "estimator_innovations", "estimator_innovation_variances"]
# PX4's settings for external vision, printed from the log (their meaning: PX4's
# src/modules/ekf2/params_*.yaml)
PARAMS = ["EKF2_EV_CTRL", "EKF2_EV_NOISE_MD", "EKF2_EVP_NOISE", "EKF2_EVA_NOISE", "EKF2_EV_DELAY",
          "EKF2_EV_GATE", "EKF2_HGT_REF", "EKF2_ACC_NOISE", "EKF2_GYR_NOISE"]


def drone_log(where):
    """The newest drone .ulg (MAV_TYPE 2, a quadcopter) under a PX4 folder, or the file given."""
    if where.endswith(".ulg"):
        return where
    logs = sorted(glob.glob(os.path.join(where, "build/px4_sitl_default/rootfs/*/log/*/*.ulg")),
                  key=os.path.getmtime, reverse=True)
    for path in logs[:6]:
        if int(ULog(path, ["vehicle_status"]).initial_parameters.get("MAV_TYPE", 0)) == 2:
            return path
    sys.exit(f"px4speed: no drone .ulg under {where}/build/px4_sitl_default/rootfs")


def read(path):
    data = {}
    log = ULog(path, TOPICS)
    settings = [f"{name} {log.initial_parameters.get(name, '?')}" for name in PARAMS]
    print("PX4 settings:", ", ".join(settings))
    for message in log.data_list:
        if message.multi_id == 0:
            data[message.name] = message.data
    missing = [name for name in TOPICS if name not in data]
    if missing:
        print("px4speed: not in the log:", ", ".join(missing))
    return data


def at(data, name, field, t):
    """The field's last value at or before t (s), NaN with no data."""
    topic = data.get(name)
    if topic is None or field not in topic:
        return float("nan")
    i = np.searchsorted(topic["timestamp"], t * 1e6, side="right") - 1
    return float(topic[field][max(i, 0)])


def ev_step(data, t0, t1):
    """The largest step (m) of the SLAM position between two of its samples in [t0, t1)."""
    topic = data.get("vehicle_visual_odometry")
    if topic is None:
        return float("nan")
    ts = topic["timestamp"] * 1e-6
    keep = np.nonzero((ts >= t0) & (ts < t1))[0]
    if len(keep) == 0:
        return float("nan")
    keep = np.concatenate(([max(keep[0] - 1, 0)], keep))
    x, y = topic["position[0]"][keep], topic["position[1]"][keep]
    steps = np.hypot(np.diff(x), np.diff(y))
    return float(steps.max()) if len(steps) else 0.0


def tilt_deg(data, t):
    w, x, y, z = (at(data, "vehicle_attitude", f"q[{i}]", t) for i in range(4))
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def truth_speed(path):
    """{sim s: true speed} from drone_truth.csv (simulation only)."""
    import csv
    out = {}
    with open(path) as handle:
        for row in csv.DictReader(handle):
            try:
                out[float(row["t"])] = float(row["true_speed"])
            except (KeyError, ValueError):
                pass
    return out


def nearest(table, t, within=0.3):
    if not table:
        return float("nan")
    key = min(table, key=lambda k: abs(k - t))
    return table[key] if abs(key - t) <= within else float("nan")


def rows(data, t0, t1, step, truth=None):
    t = t0
    while t <= t1 + 1e-9:
        asked = math.hypot(at(data, "trajectory_setpoint", "velocity[0]", t),
                           at(data, "trajectory_setpoint", "velocity[1]", t))
        flown = math.hypot(at(data, "vehicle_local_position", "vx", t),
                           at(data, "vehicle_local_position", "vy", t))
        px4 = (at(data, "vehicle_local_position", "x", t),
               at(data, "vehicle_local_position", "y", t))
        ev = (at(data, "vehicle_visual_odometry", "position[0]", t),
              at(data, "vehicle_visual_odometry", "position[1]", t))
        yield {"t": t, "asked": asked, "flown": flown, "ev_step": ev_step(data, t, t + step),
               "px4_ev": math.hypot(px4[0] - ev[0], px4[1] - ev[1]),
               "resets": at(data, "vehicle_local_position", "xy_reset_counter", t),
               "tilt": tilt_deg(data, t),
               "age": (at(data, "vehicle_visual_odometry", "timestamp", t)
                       - at(data, "vehicle_visual_odometry", "timestamp_sample", t)) / 1e3,
               "ratio": max(at(data, "estimator_innovation_test_ratios", "ev_hpos[0]", t),
                            at(data, "estimator_innovation_test_ratios", "ev_hpos[1]", t)),
               "used": at(data, "estimator_status_flags", "cs_ev_pos", t),
               "true": nearest(truth or {}, t),
               "ev_sd": math.sqrt(abs(at(data, "vehicle_visual_odometry",
                                         "position_variance[0]", t))),
               "innov": math.hypot(at(data, "estimator_innovations", "ev_hpos[0]", t),
                                   at(data, "estimator_innovations", "ev_hpos[1]", t)),
               "inn_sd": math.sqrt(abs(at(data, "estimator_innovation_variances",
                                          "ev_hpos[0]", t)))}
        t += step


def largest(table, key):
    good = [row for row in table if not math.isnan(row[key])]
    return max(good, key=lambda row: row[key]) if good else None


def main():
    args = sys.argv[1:]
    truth = None
    if "--truth" in args:
        i = args.index("--truth")
        truth = truth_speed(args[i + 1])
        del args[i:i + 2]
    if len(args) not in (3, 4):
        sys.exit(__doc__)
    t0, t1 = float(args[1]), float(args[2])
    step = float(args[3]) if len(args) == 4 else 0.25
    path = drone_log(args[0])
    print("drone log:", path)
    data = read(path)
    frame = data.get("vehicle_visual_odometry", {}).get("pose_frame")
    if frame is not None and len(frame):
        print("SLAM position frame (pose_frame): %d (1 = NED, as PX4's own position; 2 = FRD: "
              "PX4-EV is then not a distance)" % int(frame[0]))
    table = list(rows(data, t0, t1, step, truth))
    print("  sim s | asked m/s | flown m/s | true m/s | EV step m | PX4-EV m | age ms | ratio |"
          " used | EV sd | innov | inn sd | tilt deg")
    for r in table:
        print("%7.2f | %9.2f | %9.2f | %8.2f | %9.3f | %8.2f | %6.0f | %5.2f | %4.0f | %5.2f |"
              " %5.2f | %6.2f | %8.1f"
              % (r["t"], r["asked"], r["flown"], r["true"], r["ev_step"], r["px4_ev"], r["age"],
                 r["ratio"], r["used"], r["ev_sd"], r["innov"], r["inn_sd"], r["tilt"]))
    print("largest:")
    for key, what in (("asked", "asked speed"), ("flown", "flown speed"),
                      ("ev_step", "step of the SLAM position"), ("px4_ev", "PX4 to SLAM")):
        row = largest(table, key)
        if row:
            print(f"  {what:26s} {row[key]:6.2f} at {row['t']:.2f} s")
    resets = [r["resets"] for r in table if not math.isnan(r["resets"])]
    if resets:
        print(f"  PX4 position resets in the time: {resets[-1] - resets[0]:.0f}")
    print("PX4-EV growing while 'used' is 1 and 'ratio' is below 1: PX4 takes the SLAM position "
          "but trusts its own estimate more (the SLAM noise PX4 is told, or the age). 'used' 0 or "
          "'ratio' above 1: PX4 refuses the SLAM position and flies on its IMU alone.")
    print("read it so: flown above asked with no step of the SLAM position: PX4 does not follow "
          "its setpoint (its speed control). A step of the SLAM position (or a reset) just before "
          "the speed rises: PX4 flies to catch up with a jump of the SLAM pose. Asked above the "
          "limits of nav2_drone.yaml: the pilot sends more than Nav2 asked.")


if __name__ == "__main__":
    main()
