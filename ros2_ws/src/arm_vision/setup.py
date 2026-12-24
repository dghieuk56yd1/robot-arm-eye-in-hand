from glob import glob

from setuptools import setup

package_name = "arm_vision"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dghieuk56yd1",
    maintainer_email="dghieuk56yd1@users.noreply.github.com",
    description="YOLO + ByteTrack target tracking for the eye-in-hand arm",
    license="MIT",
    entry_points={"console_scripts": [
        "yolo_tracker = arm_vision.yolo_tracker_node:main",
    ]},
)
