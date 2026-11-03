import os
from glob import glob
from setuptools import find_packages, setup

package_name = "aid_person_follow"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name, ["README.md"]),
        (os.path.join("share", package_name, "launch"),
            glob(os.path.join("launch", "*launch.[pxy][yma]*"))),
        (os.path.join("share", package_name, "models"),
            glob(os.path.join("models", "*"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aidlux",
    maintainer_email="aidlux@example.com",
    description="Person detection + ReID following pipeline.",
    license="Proprietary",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "person_follower_node = aid_person_follow.person_follower_node:main",
            "person_path_planner_node = aid_person_follow.person_path_planner_node:main",
            "person_tracker_node = aid_person_follow.person_tracker_node:main",
            "tune_camera_offset = aid_person_follow.tune_camera_offset:main",
        ],
    },
)
