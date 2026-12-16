"""The survey's pictures (step 3): while the drone flies, a colour and a depth picture each time it
moved `keyframe_m` or turned `keyframe_deg`, with where the camera was. rosbag2 records them
(launch/drone_survey.launch.py); the screening (step 4) reads that recording.

  in   camera/image_raw            sensor_msgs/Image rgb8, 1920 x 1080 (OAK-D Lite IMX214)
       camera/depth                sensor_msgs/Image 32FC1 metres, 640 x 480 (its depth camera)
       mavros/local_position/pose  PX4's height and tilt
       pilot/state                 pictures only while "flying"
       /tf                         <id>/map -> <id>/base_link: the SLAM pose
       clock                       rosgraph_msgs/Clock: Gazebo's time (for timing_csv only)
  out  survey/image                sensor_msgs/CompressedImage, JPEG (a raw picture is 6 MB)
       survey/depth                sensor_msgs/Image 32FC1, as the camera gave it
       survey/camera_pose          geometry_msgs/PoseStamped in <id>/map: the camera looks along
                                   the pose's x axis (Gazebo's camera convention)
       survey/camera_info          sensor_msgs/CameraInfo of the colour picture
       survey/depth_info           sensor_msgs/CameraInfo of the depth picture
  The five of one picture have the same stamp (the time it was taken, by this computer's clock).

The camera topics are subscribed only while a picture is wanted: the bridge converts them only
then ("lazy"), so the full-size colour stream does not run all the time.

Colour and depth come separately (24 and about 5 a second): a pair is used when their Gazebo
stamps are at most `pair_dt_s` apart. Both cameras sit at the same place on the drone
(models/x500_survey, PX4's OakD-Lite model), so the depth picture shows the same view.

When the parameter timing_csv is set, one row for each picture (docs/PLAN.md part 1, step 1):
  wall          this computer's time when the picture was published
  sim           Gazebo's time then (the latest clock message; nan before the first)
  colour_sim    Gazebo's time on the colour picture: when it was taken
  depth_sim     Gazebo's time on the depth picture
  pose_wall     the time on the SLAM pose the picture got (this computer's clock)
  x, y, yaw     that pose, in <id>/map
  z, roll, pitch  PX4's height and tilt the picture got
  px4_wall      the time on that PX4 message (this computer's clock)
screening/timing.py compares these with Gazebo's true pose (truth_check's stamped_csv).

The camera intrinsics are those of the ideal pinhole Gazebo renders, from the model's SDF:
IMX214 1920 x 1080, horizontal field of view 1.204 rad; StereoOV7251 (depth) 640 x 480, 1.274 rad
(PX4-gazebo-models b6127f4, the models of PX4 v1.17.0).
"""

import array
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from survey_patrol.flight import roll_pitch_of, yaw_of
from survey_patrol.survey import Keyframes, camera_pose, intrinsics

LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def _stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class SurveyCamera(Node):
    def __init__(self):
        super().__init__("survey_camera")
        prefix = self.get_namespace().strip("/")
        p = self.declare_parameter
        self.map_frame = p("map_frame", f"{prefix}/map").value
        self.base_frame = p("base_frame", f"{prefix}/base_link").value
        self.camera_frame = p("camera_frame", f"{prefix}/camera_link").value
        self.keyframes = Keyframes(float(p("keyframe_m", 1.0).value),
                                   math.radians(float(p("keyframe_deg", 30.0).value)))
        self.pair_dt = float(p("pair_dt_s", 0.1).value)
        self.give_up_s = float(p("give_up_s", 5.0).value)
        self.quality = int(p("jpeg_quality", 90).value)
        import os
        timing = os.path.expanduser(str(p("timing_csv", "").value))
        self.timing = open(timing, "a", buffering=1) if timing else None
        if self.timing is not None and self.timing.tell() == 0:
            self.timing.write("wall,sim,colour_sim,depth_sim,pose_wall,x,y,yaw,z,roll,pitch,"
                              "px4_wall\n")
        self.sim_now = self.pose_wall = self.px4_wall = math.nan
        # the camera, from hardware.yaml (drone_survey.launch.py): the colour lens's place on
        # base_link, the pictures' sizes and their horizontal fields of view (rad)
        self.offset = list(p("camera_xyz", [0.0, 0.0, 0.0]).value)
        self.colour_info = self.camera_info(int(p("colour_width", 0).value),
                                            int(p("colour_height", 0).value),
                                            float(p("colour_hfov", 0.0).value))
        self.depth_info = self.camera_info(int(p("depth_width", 0).value),
                                           int(p("depth_height", 0).value),
                                           float(p("depth_hfov", 0.0).value))
        if min(self.colour_info.width, self.depth_info.width) <= 0:
            raise ValueError("survey_camera needs the camera from hardware.yaml: colour_width, "
                             "colour_height, colour_hfov, depth_* (drone_survey.launch.py)")

        import cv2                     # system OpenCV (apt python3-opencv); imported here so
        import numpy                   # the module loads without them
        self.cv2, self.np = cv2, numpy

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub_image = self.create_publisher(CompressedImage, "survey/image", 10)
        self.pub_depth = self.create_publisher(Image, "survey/depth", 10)
        self.pub_pose = self.create_publisher(PoseStamped, "survey/camera_pose", 10)
        self.pub_info = self.create_publisher(CameraInfo, "survey/camera_info", 10)
        self.pub_dinfo = self.create_publisher(CameraInfo, "survey/depth_info", 10)
        self.create_subscription(PoseStamped, "mavros/local_position/pose", self.on_px4,
                                 qos_profile_sensor_data)
        self.create_subscription(String, "pilot/state", self.on_pilot, LATCHED)
        if self.timing is not None:
            self.create_subscription(Clock, "clock", self.on_clock, qos_profile_sensor_data)
        self.create_timer(0.2, self.tick)
        self.create_timer(30.0, self.report)
        self.px4 = None
        self.flying = False
        self.subs = None               # the camera subscriptions while a picture is wanted
        self.wanted_since = None
        self.colour = self.depth = None
        self.taken = self.taken_30s = 0
        self.get_logger().info("survey pictures: one each %.1f m or %.0f deg while flying"
                               % (self.keyframes.distance_m,
                                  math.degrees(self.keyframes.turn_rad)))

    def camera_info(self, width, height, hfov):
        fx, fy, cx, cy = intrinsics(width, height, hfov)
        info = CameraInfo()
        info.width, info.height = width, height
        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def on_px4(self, msg):
        self.px4 = msg.pose
        self.px4_wall = _stamp_s(msg)

    def on_clock(self, msg):
        self.sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_pilot(self, msg):
        flying = msg.data == "flying"
        if flying != self.flying:
            self.get_logger().info("the drone flies: taking survey pictures" if flying else
                                   f"not flying ({msg.data}): no pictures")
        self.flying = flying
        if not flying:
            self.stop_camera()

    def slam_pose(self):
        try:
            tf = self.buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        tr = tf.transform.translation
        self.pose_wall = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        return tr.x, tr.y, yaw_of(tf.transform.rotation)

    def tick(self):
        now = self.now_s()
        if self.subs is not None:
            if now - self.wanted_since > self.give_up_s:
                self.get_logger().warning(f"no colour and depth pair within {self.give_up_s:g} s"
                                          " (are the cameras bridged? the bridge_drone part)")
                self.stop_camera()
                self.wanted_since = now        # wait as long again before asking again
            return
        if not self.flying or self.px4 is None:
            return
        if self.wanted_since is not None and now - self.wanted_since < self.give_up_s:
            return
        pose = self.slam_pose()
        if pose is not None and self.keyframes.due(*pose):
            self.colour = self.depth = None
            self.wanted_since = now
            self.subs = (
                self.create_subscription(Image, "camera/image_raw", self.on_colour,
                                         qos_profile_sensor_data),
                self.create_subscription(Image, "camera/depth", self.on_depth,
                                         qos_profile_sensor_data))

    def stop_camera(self):
        if self.subs is not None:
            for sub in self.subs:
                self.destroy_subscription(sub)
            self.subs = None

    def on_colour(self, msg):
        self.colour = msg
        self.try_pair()

    def on_depth(self, msg):
        self.depth = msg
        self.try_pair()

    def try_pair(self):
        if self.subs is None or self.colour is None or self.depth is None:
            return
        dt = _stamp_s(self.colour) - _stamp_s(self.depth)
        if abs(dt) > self.pair_dt:
            # keep the newer one and wait for the other's next picture
            if dt > 0:
                self.depth = None
            else:
                self.colour = None
            return
        pose = self.slam_pose()
        if pose is None:
            return
        self.publish(pose, self.colour, self.depth)
        self.keyframes.taken(*pose)
        self.stop_camera()
        self.wanted_since = None

    def publish(self, pose, colour, depth):
        jpeg = self.jpeg(colour)
        if jpeg is None:
            return
        taken = (_stamp_s(colour), _stamp_s(depth))   # Gazebo's times; depth's is rewritten
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = pose
        roll, pitch = roll_pitch_of(self.px4.orientation)
        (px, py, pz), (qx, qy, qz, qw) = camera_pose(x, y, yaw, self.px4.position.z, roll, pitch,
                                                     self.offset)
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = stamp, self.map_frame
        out.pose.position.x, out.pose.position.y, out.pose.position.z = px, py, pz
        o = out.pose.orientation
        o.x, o.y, o.z, o.w = qx, qy, qz, qw
        image = CompressedImage()
        image.header.stamp, image.header.frame_id = stamp, self.camera_frame
        image.format = "jpeg"
        image.data = array.array("B", jpeg)   # from bytes: fast (no check per byte)
        depth.header.stamp, depth.header.frame_id = stamp, self.camera_frame
        for info in (self.colour_info, self.depth_info):
            info.header.stamp, info.header.frame_id = stamp, self.camera_frame
        self.pub_pose.publish(out)
        self.pub_info.publish(self.colour_info)
        self.pub_dinfo.publish(self.depth_info)
        self.pub_image.publish(image)
        self.pub_depth.publish(depth)
        if self.timing is not None:
            self.timing.write(
                f"{self.now_s():.3f},{self.sim_now:.3f},{taken[0]:.3f},"
                f"{taken[1]:.3f},{self.pose_wall:.3f},{x:.4f},{y:.4f},{yaw:.5f},"
                f"{self.px4.position.z:.4f},{roll:.5f},{pitch:.5f},{self.px4_wall:.3f}\n")
        self.taken += 1
        self.taken_30s += 1

    def jpeg(self, msg):
        if msg.encoding not in ("rgb8", "bgr8"):
            self.get_logger().warning(f"colour picture in {msg.encoding!r}, expected rgb8: "
                                      "not recorded")
            return None
        np, cv2 = self.np, self.cv2
        rows = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.encoding == "rgb8":
            pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        ok, buf = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        return buf.tobytes() if ok else None

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def report(self):
        if self.taken_30s:
            self.get_logger().info(f"{self.taken_30s} survey pictures in 30 s, {self.taken} in all")
        self.taken_30s = 0


def main(args=None):
    rclpy.init(args=args)
    node = SurveyCamera()
    from rclpy.executors import ExternalShutdownException
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # The survey's launch ends it with SIGINT: rclpy then shuts its context down while
        # spin() waits, and spin() fails with "the given context is not valid" (seen in the
        # step-3 runs). That is the normal end, not an error. Any other failure is raised.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
