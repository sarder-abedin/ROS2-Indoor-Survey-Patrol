"""The survey's pictures (step 3): while the drone flies, a colour and a depth picture each time it
moved `keyframe_m` or turned `keyframe_deg`, with where the camera was. rosbag2 records them
(launch/drone_survey.launch.py); the screening (step 4) reads that recording.

  in   camera/image_raw            sensor_msgs/Image rgb8, 1920 x 1080 (OAK-D Lite IMX214)
       camera/depth                sensor_msgs/Image 32FC1 metres, 640 x 480 (its depth camera)
       mavros/local_position/pose  PX4's height and tilt
       pilot/state                 pictures only while "flying"
       /tf                         <id>/map -> <id>/base_link: the SLAM pose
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
        # where the camera sits on base_link: OakD-Lite at (.12, .03, .242) in x500_survey, its
        # sensors at (.01233, -.03, .01878) in camera_link
        self.offset = list(p("camera_xyz", [0.13233, 0.0, 0.26078]).value)
        self.colour_info = self.camera_info(1920, 1080, float(p("colour_hfov", 1.204).value))
        self.depth_info = self.camera_info(640, 480, float(p("depth_hfov", 1.274).value))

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
