"""The rover's dispatch (step 6): visits every suspicious asset for a close-up, in the order that
takes least time, then drives back to its dock. Runs in the rover's namespace (/rover).

  in   map                     nav_msgs/OccupancyGrid  the saved map (map_server, latched)
       pilot/state             std_msgs/String  rover_pilot: waiting, ready, driving, ...
       nav2/active             std_msgs/Bool  nav2_watch: every Nav2 server is active (latched)
       localization/state      std_msgs/String  localization_check (step L): a close-up only
                               when "sure"; goals also while "unsure" (AMCL needs motion to
                               correct itself); when "lost" the dispatch stops where the rover is
                               (rover_pilot has stopped it; a person checks a lost robot)
       camera/image_raw        sensor_msgs/Image  only while a close-up is taken
  calls
       compute_path_to_pose    nav2_msgs/ComputePathToPose  Nav2's planner: can the rover reach a
                               viewing place, and how long is the path between two places
       navigate_to_pose        nav2_msgs/NavigateToPose  Nav2 drives the rover there
       global_costmap/clear_entirely_global_costmap, local_costmap/clear_entirely_local_costmap
                               nav2_msgs/ClearEntireCostmap  when Nav2 says "Start occupied"
       global_costmap/get_cost_global_costmap  nav2_msgs/GetCosts  the cost under the rover then
       spin, drive_on_heading  nav2_msgs/Spin, DriveOnHeading  when Nav2 will not move the rover:
                               a short move out, checked against its body and the lidar (scan,
                               sensor_msgs/LaserScan)
  files
       assets                  the screening's asset list (<run>/survey/assets.yaml): positions
                               on the drone's map, which is the rover's map (the saved map)
       out_dir/dispatch.yaml   what happened: the order, each stop, its result, the paths
       out_dir/closeups/       the rover's close-up picture of each visited asset

What a close-up "shows" (confirmed or cleared) comes from THE FAULT TABLE of scenario.yaml. At a
real site (sites/<site>/site.yaml) it is "to review": a person judges the picture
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
from nav2_msgs.action import ComputePathToPose, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float64, String

from tf2_ros import Buffer, TransformException, TransformListener

from survey_patrol import dispatch, hardware, localization

CANDIDATES = 8          # viewing places per asset that the planner is asked about
# reachable viewing places kept per asset: the first, and two to try when Nav2 cannot get the
# rover to it (each at least 1 m from the others)
PLACES = 3
STEP_AWAY_M = 0.5       # at most this far away from a place where Nav2 will not move the rover
# room kept free around a viewing place, beyond the rover's footprint (dispatch.view_poses)
VIEW_ROOM_M = 0.35


class Lost(Exception):
    """The rover is lost (step L): rover_pilot has stopped it."""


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
        self.settle_s = float(p("settle_s", 1.5).value)
        self.ready_timeout_s = float(p("ready_timeout_s", 900.0).value)
        self.goal_timeout_s = float(p("goal_timeout_s", 300.0).value)
        # how long a rover that just stopped may need to be sure: the time a better state must
        # hold (survey_patrol/localization.py), twice
        self.frame = f"{self.get_namespace().strip('/')}/map"
        # the escape move checks the lidar against the rover's real body, no margin; a viewing
        # place keeps the footprint (with the margin) and VIEW_ROOM_M free (hardware.yaml)
        hw = hardware.load()
        # how long a rover that just stopped may need to be sure: twice the time a better state
        # must hold (survey_patrol/localization.py)
        self.sure_wait_s = 2 * localization.limits(hw, 0.05)["back_s"]
        body = hw["rover"]["body"]
        self.body_half = (float(body["length"]) / 2, float(body["width"]) / 2)
        self.lidar_x = hardware.mount(hw, "rover.lidar_2d")[0][0]
        self.view_clearance = math.hypot(*hardware.footprint(hw)[0]) + VIEW_ROOM_M
        self.speed = float(p("speed_m_s", float(hw["rover"]["limits"]["speed"])).value)
        # the pan-tilt points the camera at the asset; the tilt axis is the pivot
        pt = hw["rover"]["pan_tilt"]
        (mx, my, mz), _ = hardware.mount(hw, "rover.pan_tilt")
        self.pivot = (mx, my, mz + float(pt["tilt_height"]))
        self.pan_range, self.tilt_range = pt["pan_range"], pt["tilt_range"]
        self.pan_tilt_speed = math.radians(float(pt["speed"]))
        # the camera is aimed from where the rover stands, not from the goal: Nav2 stops within
        # 0.25 m and 0.25 rad of it (nav2_rover.yaml), up to 27 deg off at 1.1 m
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.pan_pub = self.create_publisher(Float64, "pan_tilt/pan", 10)
        self.tilt_pub = self.create_publisher(Float64, "pan_tilt/tilt", 10)
        self.grid = None
        self.pilot = None
        self.image = None
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched())
        self.create_subscription(String, "pilot/state", self.on_pilot, latched())
        self.nav2_active = False
        self.create_subscription(Bool, "nav2/active", self.on_nav2, latched())
        self.located = None
        self.create_subscription(String, "localization/state", self.on_located, latched())
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.spin = ActionClient(self, Spin, "spin")
        self.heading = ActionClient(self, DriveOnHeading, "drive_on_heading")
        self.clear = [self.create_client(ClearEntireCostmap, f"{c}/clear_entirely_{c}")
                      for c in ("global_costmap", "local_costmap")]
        try:                                   # GetCosts: Nav2 1.3 and later
            from nav2_msgs.srv import GetCosts
            self.costs = self.create_client(GetCosts, "global_costmap/get_cost_global_costmap")
        except ImportError:
            self.costs = None

    # -- inputs (the executor's thread) ------------------------------------------------------
    def on_map(self, msg):
        i = msg.info
        self.grid = dispatch.Grid(i.width, i.height, i.resolution, i.origin.position.x,
                                  i.origin.position.y, list(msg.data))

    def on_pilot(self, msg):
        self.pilot = msg.data

    def on_located(self, msg):
        self.located = msg.data

    def on_nav2(self, msg):
        self.nav2_active = bool(msg.data)

    def on_image(self, msg):
        self.image = msg

    def on_scan(self, msg):
        self.scan = msg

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
        # a rover lost while driving: Nav2's goal is cancelled at once (rover_pilot has already
        # stopped it; Nav2 would go on trying, its recoveries too) and the dispatch stops
        # (2026-12-18, the rover turned by hand: it stood still, but the dispatch waited)
        finished = self.wait(lambda: done.done() or self.located == "lost", timeout_s)
        if not done.done():
            handle.cancel_goal_async()
            if finished:
                raise Lost()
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

    def sure_here(self):
        """True when the rover, standing at a viewing place, is sure of its place (step L),
        after at most sure_wait_s. Raises Lost when it is lost."""
        self.not_lost()
        return self.wait(lambda: self.located == "sure", self.sure_wait_s)

    def not_lost(self):
        if self.located == "lost":
            raise Lost()

    def drive_once(self, goal):
        """Nav2 drives the rover to goal (x, y, yaw): (reached, why, Nav2's error code)."""
        self.not_lost()
        request = NavigateToPose.Goal()
        request.pose = self.pose(*goal)
        status, result = self.goal_result(self.nav, request, self.goal_timeout_s)
        if status == GoalStatus.STATUS_SUCCEEDED:
            return True, "", 0
        if status is None:
            return False, result, None
        why = getattr(result, "error_msg", "") or f"status {status}"
        return False, why, getattr(result, "error_code", None)

    def drive(self, goal):
        """drive_once; when it fails, free the rover (unstick) and try the same goal again, at
        most twice. Not only "Start occupied": a rover whose footprint touches an obstacle is
        also refused by the path follower ("Controller patience exceeded", run
        20261216_154343) and by the backup ("Collision Ahead")."""
        reached, why, code = self.drive_once(goal)
        for step in (1, 2):
            if reached:
                break
            self.not_lost()             # a lost rover is stopped: no escape move either
            blocked = dispatch.start_blocked(code, why)
            self.unstick(step, dispatch.start_of(why) if blocked else None, why, blocked)
            reached, why, code = self.drive_once(goal)
        return reached, why

    def cost_at(self, at):
        """The global costmap's cost at (x, y) (0 free .. 254 obstacle), or None."""
        if self.costs is None or at is None or not self.costs.wait_for_service(timeout_sec=2.0):
            return None
        request = self.costs.srv_type.Request()
        request.use_footprint = False
        request.poses = [self.pose(at[0], at[1], 0.0)]
        future = self.costs.call_async(request)
        if not self.wait(future.done, 5.0) or future.result() is None:
            return None
        costs = list(future.result().costs)
        return round(costs[0]) if costs else None

    def call(self, client, request, timeout_s=10.0):
        if not client.wait_for_service(timeout_sec=2.0):
            return False
        future = client.call_async(request)
        return self.wait(future.done, timeout_s) and future.result() is not None

    def unstick(self, step, at, why, blocked):
        """Free a rover that Nav2 will not move. Step 1 after "Start occupied": clear both
        costmaps (old lidar marks under the rover). Otherwise: move it out with
        dispatch.escape_move, checked against the rover's real body and the lidar's points, so
        Nav2's own collision checks (its footprint has a margin, and that footprint may already
        touch the obstacle) are turned off for this one short, slow move."""
        where = f" at ({at[0]:.2f}, {at[1]:.2f})" if at else ""
        if blocked and step == 1:
            before = self.cost_at(at)
            cleared = sum(self.call(c, ClearEntireCostmap.Request()) for c in self.clear)
            after = self.cost_at(at)
            say(f"rover: Nav2 says the rover stands in an obstacle{where} (Start occupied"
                + ("" if before is None else f", cost {before} there")
                + f"): cleared {cleared} of 2 costmaps"
                + ("" if after is None else f", cost there now {after}") + "; trying again")
            time.sleep(1.0)                    # the costmaps fill again from the lidar
            return
        self.scan = None
        sub = self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.wait(lambda: self.scan is not None, 3.0)
        self.destroy_subscription(sub)
        if self.scan is None:
            say(f"rover: Nav2 did not move the rover ({why}); no lidar scan to find a way out")
            return
        move = dispatch.escape_move(list(self.scan.ranges), self.scan.angle_min,
                                    self.scan.angle_increment, self.lidar_x, *self.body_half,
                                    max_m=STEP_AWAY_M)
        if move is None:
            say(f"rover: Nav2 did not move the rover{where} ({why}); the lidar shows no safe "
                "move for its body: it stays")
            return
        heading, distance, turn_free = move
        say(f"rover: Nav2 did not move the rover{where} ({why}): turning "
            f"{math.degrees(heading):.0f} deg and driving {distance:.2f} m, checked against "
            "its body and the lidar")
        if abs(heading) > math.radians(5):
            turn = Spin.Goal()
            turn.target_yaw = float(heading)
            turn.time_allowance.sec = 20
            turn.disable_collision_checks = turn_free
            status, _ = self.goal_result(self.spin, turn, 30.0)
            if status != GoalStatus.STATUS_SUCCEEDED:
                say(f"rover: the turn did not finish (status {status})")
                return
        away = DriveOnHeading.Goal()
        away.target.x = float(distance)
        away.speed = 0.1
        away.time_allowance.sec = 15
        away.disable_collision_checks = True
        status, _ = self.goal_result(self.heading, away, 25.0)
        if status != GoalStatus.STATUS_SUCCEEDED:
            say(f"rover: the move away did not finish (status {status})")

    def where(self, fallback):
        """The rover's pose (x, y, yaw) in the map now, from the transforms; fallback when
        there is none."""
        ns = self.frame.split("/")[0]
        try:
            t = self.tf.lookup_transform(self.frame, f"{ns}/base_link", Time())
        except TransformException as error:
            say(f"rover: no pose from the transforms ({error}): the camera aims from the goal")
            return fallback
        q, p = t.transform.rotation, t.transform.translation
        return (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def point(self, pan, tilt):
        """Send the pan-tilt to (pan, tilt) rad and wait until it can be there."""
        for pub, angle in ((self.pan_pub, pan), (self.tilt_pub, tilt)):
            pub.publish(Float64(data=float(angle)))
        time.sleep(math.pi / self.pan_tilt_speed)   # the longest turn: half a circle

    def close_up(self, asset, result):
        """The rover's camera picture now, with a banner; its path in out_dir, or None."""
        import cv2
        import numpy as np

        time.sleep(self.settle_s)          # stand still: no blur, the camera points at the asset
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
        colour = {"confirmed": (0, 0, 220), "cleared": (0, 160, 0)}.get(result, (0, 200, 255))
        source = "a person judges" if result == "to review" else "fault table"
        cv2.rectangle(picture, (0, 0), (msg.width, 34), (0, 0, 0), -1)
        cv2.putText(picture, f"{asset['id']}: {result} ({source})", (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        folder = os.path.join(self.out_dir, "closeups")
        os.makedirs(folder, exist_ok=True)
        path = os.path.join(folder, f"{asset['id']}.jpg")
        cv2.imwrite(path, picture)
        return os.path.relpath(path, self.out_dir)

    # -- the dispatch ------------------------------------------------------------------------
    def run(self):
        report = {}
        try:
            return self.visit(report)
        except Lost:
            report["lost"] = True
            say("rover: lost (its lidar does not fit the map: see the localization lines): the "
                "dispatch stops, the rover stands still where it is; a person must check it")
            return self.write(report, 1)

    def visit(self, report):
        with open(self.assets_file) as handle:
            asset_list = yaml.safe_load(handle) or {}
        todo = dispatch.suspects(asset_list)
        report.update({"assets": self.assets_file, "start": [round(v, 3) for v in self.start],
                       "stops": [], "unreachable": [], "order": []})
        if not todo:
            say("dispatch: no suspicious asset: the rover stays on its dock")
            return self.write(report, 0)
        names = ", ".join(a["id"] for a in todo)
        say(f"dispatch: {len(todo)} suspicious asset(s) to visit: {names}")

        if not self.wait(lambda: self.grid is not None, 120.0):
            say("dispatch FAILED: no saved map on /rover/map after 120 s (the map_rover part)")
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
            for goal in dispatch.distinct(dispatch.view_poses(
                    self.grid, target, clearance_m=self.view_clearance))[:CANDIDATES]:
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
                if dispatch.pans_all_round(self.pan_range):
                    # the camera turns to the asset: arrive as the path comes in (no turn on the
                    # spot in a narrow aisle); the first place's path is the planned one
                    path = paths.get((previous, k)) if n == 1 else None
                    goal = (goal[0], goal[1], dispatch.arrival_heading(path, goal[2]))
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
            if reached and not self.sure_here():
                stop["result"] = dispatch.NOT_SURE
                previous = k
            elif reached:
                here = self.where(goal)
                stop["stood"] = [round(v, 3) for v in here]
                pan, tilt, in_reach = dispatch.aim(here, self.pivot, asset["at_map"],
                                                   self.pan_range, self.tilt_range)
                stop["pan_tilt_deg"] = [round(math.degrees(pan)), round(math.degrees(tilt))]
                if not in_reach:
                    say(f"rover: {asset['id']} is past the pan-tilt's reach from here: the "
                        "camera points as near as it can")
                self.point(pan, tilt)
                stop["result"] = asset["close_up"]
                stop["close_up"] = self.close_up(asset, stop["result"])
                self.point(0.0, 0.0)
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
        count = {r: sum(1 for s in report["stops"] if s["result"] == r)
                 for r in ("confirmed", "cleared", "to review")}
        unchecked = len(report["stops"]) - sum(count.values()) + len(report["unreachable"])
        review = f", {count['to review']} to review" if count["to review"] else ""
        say(f"dispatch done: {count['confirmed']} confirmed, {count['cleared']} cleared{review}, "
            f"{unchecked} not checked, in {report['driven_s'] / 60:.0f} min")
        return self.write(report, 0)

    def write(self, report, code):
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, "dispatch.yaml"), "w") as handle:
            handle.write("# The rover's dispatch (step 6). Positions: the saved map (the drone's "
                         "map frame). result: from the fault table (simulation) or 'to review' "
                         "(a real site: a person judges the close-up).\n")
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
        # stop the spin thread and wait until it has left the executor before the node is
        # destroyed: destroying it under a running wait set crashes (segmentation fault)
        executor.shutdown()
        spinner.join(timeout=5.0)
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
