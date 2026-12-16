from setuptools import find_packages, setup

PACKAGE = "survey_patrol"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="sarder-abedin",
    maintainer_email="sarder.abedin@gmail.com",
    description="The glue nodes of the indoor survey patrol.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "readiness = survey_patrol.readiness:main",
            "drone_frames = survey_patrol.drone_frames:main",
            "slam_to_px4 = survey_patrol.slam_to_px4:main",
            "drone_pilot = survey_patrol.drone_pilot:main",
            "survey_camera = survey_patrol.survey_camera:main",
            "survey_cloud = survey_patrol.survey_cloud:main",
            "survey_mission = survey_patrol.survey_mission:main",
            "wheel_odometry = survey_patrol.wheel_odometry:main",
            "scan_odometry = survey_patrol.scan_odometry:main",
            "rover_pilot = survey_patrol.rover_pilot:main",
            "rover_scan = survey_patrol.rover_scan:main",
            "dispatcher = survey_patrol.dispatcher:main",
            "nav2_watch = survey_patrol.nav2_watch:main",
            "truth_check = survey_patrol.truth_check:main",
            "start_pose = survey_patrol.start_pose:main",
            "imu_without_truth = survey_patrol.imu_without_truth:main",
            "pose_recorder = survey_patrol.pose_recorder:main",
            "mola_frames = survey_patrol.mola_frames:main",
            "flat_map = survey_patrol.flat_map:main",
        ],
    },
)
