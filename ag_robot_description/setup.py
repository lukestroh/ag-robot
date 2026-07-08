from setuptools import find_packages, setup

import os
import glob

package_name = "ag_robot_description"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "config"),
            glob.glob("config/*.yaml"),
        ),
        (os.path.join("share", package_name, "rviz"), glob.glob("rviz/*.rviz")),
        (
            os.path.join("share", package_name, "urdf"),
            glob.glob("urdf/*.xacro"),
        ),
        (
            os.path.join("share", package_name, "srdf"),
            glob.glob("srdf/*.xacro"),
        ),
        (os.path.join("share", package_name, "srdf"), glob.glob("srdf/*.srdf")),
        (
            os.path.join("share", package_name, "launch"),
            glob.glob("launch/*.launch.py"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="lukestroh",
    maintainer_email="luke.strohbehn@gmail.com",
    description="Description package for the Ag Robot",
    license="BSD-3-Clause",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [],
    },
)
