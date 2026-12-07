"""The rover's dispatch (step 6): visits every suspicious asset for a close-up, in the order that
takes least time, then drives back to its dock. Runs in the rover's namespace (/rover).

  in   map                     nav_msgs/OccupancyGrid  the saved map (map_server, latched)
       pilot/state             std_msgs/String  rover_pilot: waiting, ready, driving, ...
       nav2/active             std_msgs/Bool  nav2_watch: every Nav2 server is active (latched)
       camera/image_raw        sensor_msgs/Image  only while a close-up is taken
  calls
       compute_path_to_pose    nav2_msgs/ComputePathToPose  Nav2's planner: can the rover reach a
                               viewing place, and how long is the path between two places
       navigate_to_pose        nav2_msgs/NavigateToPose  Nav2 drives the rover there
  files
       assets                  the screening's asset list (<run>/survey/assets.yaml): positions
                               on the drone's map, which is the rover's map (the saved map)
       out_dir/dispatch.yaml   what happened: the order, each stop, its result, the paths
       out_dir/closeups/       the rover's close-up picture of each visited asset

What a close-up "shows" (confirmed or cleared) comes from THE FAULT TABLE of scenario.yaml
(assets.yaml close_up): Gazebo has no heat, leak or gauge needle. The picture is the rover's real
camera picture at that place. Everything else is real processing: the viewing places from the
saved map (survey_patrol/dispatch.py), the paths from Nav2, the order from Google OR-Tools.

Each line it prints is one event of the scenario tab. Parameters: assets, out_dir, start_x,
start_y, start_yaw (the rover's dock in the map: scripts/settings.py rover_start), speed_m_s (for
the time estimate), settle_s (stand still before the picture), ready_timeout_s, goal_timeout_s.
"""

import math
import os
import sys
import threading
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from survey_patrol import dispatch

CANDIDATES = 8          # viewing places per asset that the planner is asked about
# reachable viewing places kept per asset: the first, and two to try when Nav2 cannot get the
# rover to it (each at least 1 m from the others)
PLACES = 3


def say(text):
    print(time.strftime("%H:%M:%S ") + text, flush=True)


def latched():
    return QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class Dispatcher(Node):
    def __init__(self):
        super().__init__("dispatcher")
        p = self.declare_parameter
        self.assets_file = str(p("assets", "").value)
        self.out_dir = os.path.expanduser(str(p("out_dir", "dispatch").value))
        self.start = (float(p("start_x", 0.0).value), float(p("start_y", 0.0).value),
                      float(p("start_yaw", 0.0).value))
        self.speed = float(p("speed_m_s", 0.4).value)
        self.settle_s = float(p("settle_s", 1.5).value)
        self.ready_timeout_s = float(p("ready_timeout_s", 900.0).value)
        self.goal_timeout_s = float(p("goal_timeout_s", 300.0).value)
        self.frame = f"{self.get_namespace().strip('/')}/map"
        self.grid = None
        self.pilot = None
        self.image = None
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched())
        self.create_subscription(String, "pilot/state", self.on_pilot, latched())
        self.nav2_active = False
        self.create_subscription(Bool, "nav2/active", self.on_nav2, latched())
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

    # -- inputs (the executor's thread) ------------------------------------------------------
    def on_map(self, msg):
        i = msg.info
        self.grid = dispatch.Grid(i.width, i.height, i.resolution, i.origin.position.x,
                                  i.origin.position.y, list(msg.data))

    def on_pilot(self, msg):
        self.pilot = msg.data

    def on_nav2(self, msg):
        self.nav2_active = bool(msg.data)

    def on_image(self, msg):
        self.image = msg

    # -- helpers (the main thread) -----------------------------------------------------------
    @staticmethod
    def wait(condition, timeout_s):
        end = time.monotonic() + timeout_s
        while not condition():
            if time.monotonic() > end:
                return False
            time.sleep(0.1)
        return True

    def pose(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def goal_result(self, client, goal, timeout_s):
        """(status, result) of one action goal, or (None, why)."""
        sent = client.send_goal_async(goal)
        if not self.wait(sent.done, 10.0) or sent.result() is None:
            return None, "no answer to the goal"
        handle = sent.result()
        if not handle.accepted:
            return None, "the goal was rejected"
        done = handle.get_result_async()
        if not self.wait(done.done, timeout_s):
            handle.cancel_goal_async()
            return None, f"not done after {timeout_s:.0f} s"
        return done.result().status, done.result().result

    def plan(self, start, goal):
        """Nav2's path from start to goal (both (x, y, yaw)) as (x, y) points, or None."""
        request = ComputePathToPose.Goal()
        request.start, request.goal = self.pose(*start), self.pose(*goal)
        request.use_start = True
        status, result = self.goal_result(self.planner, request, 30.0)
        if status != GoalStatus.STATUS_SUCCEEDED or not result.path.poses:
            return None
        return [(s.pose.position.x, s.pose.position.y) for s in result.path.poses]

    def drive(self, goal):
        """Nav2 drives the rover to goal (x, y, yaw): (reached, why)."""
        request = NavigateToPose.Goal()
        request.pose = self.pose(*goal)
        status, result = self.goal_result(self.nav, request, self.goal_timeout_s)
        if status == GoalStatus.STATUS_SUCCEEDED:
            return True, ""
        if status is None:
            return False, result
        why = getattr(result, "error_msg", "") or f"status {status}"
        return False, why

    def close_up(self, asset, result):
        """The rover's camera picture now, with a banner; its path in out_dir, or None."""
        import cv2
        import numpy as np

        time.sleep(self.settle_s)          # stand still: no blur, the camera faces the asset
        self.image = None
        sub = self.create_subscription(Image, "camera/image_raw", self.on_image,
                                       qos_profile_sensor_data)
        got = self.wait(lambda: self.image is not None, 10.0)
        self.destroy_subscription(sub)
        if not got:
            say("rover: no camera picture in 10 s (/rover/camera/image_raw): close-up missing")
            return None
        msg = self.image
        channels = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4}.get(msg.encoding)
        if channels is None:
            say(f"rover: camera encoding {msg.encoding!r} is not known: close-up missing")
            return None
        rows = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
        picture = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
        code = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR,
                "bgra8": cv2.COLOR_BGRA2BGR}.get(msg.encoding)
        picture = cv2.cvtColor(picture, code) if code is not None else picture.copy()
        colour = (0, 0, 220) if result == "confirmed" else (0, 160, 0)
        cv2.rectangle(picture, (0, 0), (msg.width, 34), (0, 0, 0), -1)
        cv2.putText(picture, f"{asset['id']}: {result} (fault table)", (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        folder = os.path.join(self.out_dir, "closeups")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"{asset['id']}.jpg")
        cv2.imwrite(path, picture)
        return os.path.relpath(path, self.out_dir)

    # -- the dispatch ------------------------------------------------------------------------
    def run(self):
        with open(self.assets_file) as handle:
            asset_list = yaml.safe_load(handle) or {}
        todo = dispatch.suspects(asset_list)
        report = {"assets": self.assets_file, "start": [round(v, 3) for v in self.start],
                  "stops": [], "unreachable": [], "order": []}
        if not todo:
            say("dispatch: no suspicious asset: the rover stays on its dock")
            return self.write(report, 0)
        names = ", ".join(a["id"] for a in todo)
        say(f"dispatch: {len(todo)} suspicious asset(s) to visit: {names}")

        if not self.wait(lambda: self.grid is not None, 120.0):
            say("dispatch FAILED: no saved map on /rover/map after 120 s (the loc_rover part)")
            return self.write(report, 1)
        say("dispatch: waiting until the rover is ready on the saved map ...")
        if not self.wait(lambda: self.pilot == "ready", self.ready_timeout_s):
            say(f"dispatch FAILED: the rover is not ready after {self.ready_timeout_s:.0f} s "
                f"(its pilot says {self.pilot!r}; look at the rover tab)")
            return self.write(report, 1)
        # Nav2 asked before its bringup ended rejects every goal (run 20261207_111409); and
        # questions to the planner during the bringup only slow it down
        say("dispatch: waiting until the rover's Nav2 is active ...")
        if not self.wait(lambda: self.nav2_active, self.ready_timeout_s):
            say(f"dispatch FAILED: the rover's Nav2 is not active after "
                f"{self.ready_timeout_s:.0f} s (look at the drive_rover lines: nav2_watch)")
            return self.write(report, 1)
        for client, name in ((self.planner, "compute_path_to_pose"),
                             (self.nav, "navigate_to_pose")):
            if not client.wait_for_server(timeout_sec=60.0):
                say(f"dispatch FAILED: Nav2's {name} is not there (the drive_rover part)")
                return self.write(report, 1)

        # 1. viewing places per asset that the planner can reach from the dock: the first is
        # the one planned with, the others are tried when Nav2 cannot get the rover to it
        places, reachable, options = [self.start], [], {}
        for asset in todo:
            target = asset["at_map"][:2]
            found = []
            for goal in dispatch.distinct(dispatch.view_poses(self.grid, target))[:CANDIDATES]:
                if self.plan(self.start, goal) is not None:
                    found.append(goal)
                    if len(found) == PLACES:
                        break
            if not found:
                say(f"dispatch: no reachable place to see {asset['id']} from: it is skipped")
                report["unreachable"].append(asset["id"])
                continue
            places.append(found[0])
            options[asset["id"]] = found
            reachable.append(asset)
        if not reachable:
            say("dispatch: no suspicious asset can be reached")
            return self.write(report, 1)

        # 2. Nav2's path lengths between all places, 3. OR-Tools' order
        n = len(places)
        paths = {}
        costs = [[0.0] * n for _ in range(n)]
        for i in range(n):
            for j in range(n):
                if i != j:
                    paths[i, j] = self.plan(places[i], places[j])
                    costs[i][j] = (None if paths[i, j] is None
                                   else dispatch.path_length(paths[i, j]))
        order, metres = dispatch.visit_order(costs)
        report["order"] = [reachable[k - 1]["id"] for k in order]
        report["planned_m"] = round(metres, 1)
        report["estimated_s"] = round(metres / self.speed)
        say(f"dispatch: order {' -> '.join(report['order'])} -> dock: {metres:.0f} m, about "
            f"{metres / self.speed / 60:.0f} min (OR-Tools on Nav2's path lengths)")

        # 4. the visits
        started, previous = time.monotonic(), 0
        for k in order:
            asset = reachable[k - 1]
            say(f"rover: driving to {asset['id']} ({asset['class']})")
            tries = options[asset["id"]]
            for n, goal in enumerate(tries, 1):
                reached, why = self.drive(goal)
                if reached:
                    break
                if n < len(tries):
                    say(f"rover: {asset['id']} not reached ({why}); trying another place to "
                        f"see it from ({n + 1} of {len(tries)})")
                    time.sleep(2.0)
            stop = {"id": asset["id"], "class": asset["class"], "suspect": asset["suspect"],
                    "at_map": asset["at_map"], "view": [round(v, 3) for v in goal],
                    "path": [[round(x, 2), round(y, 2)] for x, y in
                             dispatch.thin(paths.get((previous, k)) or [])]}
            if reached:
                stop["result"] = asset["close_up"]
                stop["close_up"] = self.close_up(asset, stop["result"])
                previous = k
            else:
                stop["result"] = "not reached"
                stop["why"] = why
            say(dispatch.stop_line(asset, stop["result"]))
            report["stops"].append(stop)

        say("rover: driving back to its dock")
        home, why = self.drive(self.start)
        report["back_on_dock"] = home
        report["home_path"] = [[round(x, 2), round(y, 2)] for x, y in
                               dispatch.thin(paths.get((previous, 0)) or [])]
        report["driven_s"] = round(time.monotonic() - started)
        say("rover: back on its dock" if home else f"rover: not back on its dock ({why})")
        found = [s for s in report["stops"] if s["result"] == "confirmed"]
        cleared = [s for s in report["stops"] if s["result"] == "cleared"]
        say(f"dispatch done: {len(found)} confirmed, {len(cleared)} cleared, "
            f"{len(report['stops']) - len(found) - len(cleared) + len(report['unreachable'])} "
            f"not checked, in {report['driven_s'] / 60:.0f} min")
        return self.write(report, 0)

    def write(self, report, code):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, "dispatch.yaml"), "w") as handle:
            handle.write("# The rover's dispatch (step 6). Positions: the saved map (the drone's "
                         "map frame). result: from the fault table.\n")
            yaml.safe_dump(report, handle, sort_keys=False, default_flow_style=None)
        return code


def main(args=None):
    rclpy.init(args=args)
    node = Dispatcher()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    code = 1
    try:
        code = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
