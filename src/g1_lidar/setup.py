"""Install g1_lidar as an ament_python package (flat layout, like g1_camera).

Running straight from the checkout needs no build:

    PYTHONPATH=src python3 -m g1_lidar.node

Building gives ``ros2 run g1_lidar lidar`` and installs launch/config files:

    colcon build --packages-select g1_lidar
    source install/setup.bash
    ros2 launch g1_lidar lidar.launch.py
"""

from glob import glob
from setuptools import setup

PACKAGE = "g1_lidar"

setup(
    name=PACKAGE,
    version="0.1.0",
    description="Read-only Livox MID-360 point cloud interface for the Unitree G1",
    license="Apache-2.0",
    packages=[PACKAGE],
    package_dir={PACKAGE: "."},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/config", glob("config/*.yaml") + glob("config/*.json")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="kailab0003",
    maintainer_email="kailab0003@example.com",
    entry_points={
        "console_scripts": [
            "lidar = g1_lidar.node:main",
        ],
    },
)
