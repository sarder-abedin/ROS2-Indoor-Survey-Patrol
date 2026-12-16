"""What PX4 did with the SLAM pose: read the drone's PX4 flight log (.ulg), one row a second.

A diagnosis aid (no test): .venv-px4/bin/python tools/px4why.py external/PX4-Autopilot FROM_S TO_S
(times in Gazebo seconds, as in drone_truth.csv).
"""
import glob
import math
import os
import sys

from pyulog import ULog

px4 = sys.argv[1]
t0, t1 = float(sys.argv[2]), float(sys.argv[3])
logs = []
for f in glob.glob(os.path.join(px4, "build/px4_sitl_default/rootfs/*/log/*/*.ulg")):
    logs.append((os.path.getmtime(f), f))
drone = None
for _, f in sorted(logs, reverse=True)[:6]:
    u = ULog(f, ["vehicle_local_position"])
    # MAV_TYPE names the vehicle: 2 a quadcopter (the drone), 10 a ground rover
    print("log %s: MAV_TYPE %s" % (f, u.initial_parameters.get("MAV_TYPE")))
    if int(u.initial_parameters.get("MAV_TYPE", 0)) == 2:
        drone = f
        break
if drone is None:
    sys.exit("px4why: no drone .ulg under %s/build/px4_sitl_default/rootfs" % px4)
print("drone log:", drone)
names = ["vehicle_local_position", "vehicle_visual_odometry", "estimator_innovation_test_ratios",
         "estimator_status_flags", "vehicle_status",
         "vehicle_attitude"]
u = ULog(drone, names)
d = {}
for m in u.data_list:
    if m.multi_id == 0:
        d[m.name] = m.data
for n in names:
    print(n, "found" if n in d else "MISSING")


def at(name, field, t):
    m = d.get(name)
    if m is None or field not in m:
        return float("nan")
    ts = m["timestamp"]
    lo, hi = 0, len(ts) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if ts[mid] * 1e-6 < t:
            lo = mid + 1
        else:
            hi = mid
    return float(m[field][lo])


def yaw_q(name, t, pre="q"):
    w, x, y, z = (at(name, "%s[%d]" % (pre, i), t) for i in range(4))
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def ned_to_enu_deg(h):
    """PX4 heading (from north, clockwise) to ROS yaw (from east, anticlockwise)."""
    return (90 - h + 180) % 360 - 180


print("columns: sim s | PX4 x y (ROS map, m) | PX4 yaw | SLAM yaw sent | SLAM age at PX4 ms |"
      " test ratio heading, ev_pos | resets xy, heading | EV pos, EV yaw used |"
      " nav_state failsafe |"
      " tilt deg")
t = t0
while t <= t1:
    x, y = at("vehicle_local_position", "y", t), at("vehicle_local_position", "x", t)   # NED -> ENU
    h = ned_to_enu_deg(math.degrees(at("vehicle_local_position", "heading", t)))
    ev = ned_to_enu_deg(yaw_q("vehicle_visual_odometry", t))
    age = (at("vehicle_visual_odometry", "timestamp", t)
           - at("vehicle_visual_odometry", "timestamp_sample", t)) / 1e3
    tr_h = at("estimator_innovation_test_ratios", "heading", t)
    tr_p = max(at("estimator_innovation_test_ratios", "ev_hpos[0]", t),
               at("estimator_innovation_test_ratios", "ev_hpos[1]", t))
    rxy = at("vehicle_local_position", "xy_reset_counter", t)
    rh = at("vehicle_local_position", "heading_reset_counter", t)
    evp = at("estimator_status_flags", "cs_ev_pos", t)
    evy = at("estimator_status_flags", "cs_ev_yaw", t)
    ns = at("vehicle_status", "nav_state", t)
    fs = at("vehicle_status", "failsafe", t)
    w, qx, qy, qz = (at("vehicle_attitude", "q[%d]" % i, t) for i in range(4))
    tilt = math.degrees(math.acos(max(-1, min(1, 1 - 2 * (qx * qx + qy * qy)))))
    print("%6.1f | %7.2f %7.2f | %5.0f | %5.0f | %6.0f | %5.2f %5.2f | %3.0f %3.0f |"
          " %1.0f %1.0f | %2.0f %1.0f | %4.0f"
          % (t, x, y, h, ev, age, tr_h, tr_p, rxy, rh, evp, evy, ns, fs, tilt))
    t += 1.0
