from glob import glob
from setuptools import find_packages, setup

package_name = "oak_camera_calibration"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + ["config/usb_oak_live_stereo.json"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/tools", [
            "tools/oak_live_depth_worker.py", "tools/usb_oak_stereo_calibration_worker.py",
        ]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="rosmatch",
    maintainer_email="rosmatch@example.com",
    description="Tools for OAK hand-eye calibration image capture.",
    license="TODO",
    entry_points={
        "console_scripts": [
            "capture_oak_snapshot = oak_camera_calibration.capture_oak_snapshot:main",
            "compute_handeye = oak_camera_calibration.compute_handeye:main",
            "oak_camera_gui = oak_camera_calibration.oak_camera_gui:main",
            "oak_sample_gui = oak_camera_calibration.oak_sample_gui:main",
            "robot_jog_gui = oak_camera_calibration.robot_jog_gui:main",
            "semi_auto_handeye_session = oak_camera_calibration.semi_auto_handeye_session:main",
        ],
    },
)
