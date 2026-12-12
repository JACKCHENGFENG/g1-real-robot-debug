"""Install the g1_camera bridge as an ament_python package.

The package uses a flat layout -- ``g1_camera/__init__.py`` is this very
directory -- which keeps ``PYTHONPATH=src`` working with no build step. The
``package_dir`` mapping below is what tells setuptools that.

Running straight from the checkout needs no build at all:

    PYTHONPATH=src python3 -m g1_camera.node --host 192.168.123.164

Building gives ``ros2 run g1_camera camera`` and installs the launch/config
files into the package share directory:

    colcon build --packages-select g1_camera
    source install/setup.bash
    ros2 launch g1_camera camera.launch.py
"""

from glob import glob
from setuptools import setup

PACKAGE = "g1_camera"

setup(
    name=PACKAGE,
    version="0.1.0",
    description="teleimager ZMQ -> sensor_msgs/Image bridge for the Unitree G1",
    license="Apache-2.0",
    packages=[PACKAGE],
    package_dir={PACKAGE: "."},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "numpy", "opencv-python", "pyzmq"],
    zip_safe=True,
    maintainer="kailab0003",
    maintainer_email="kailab0003@example.com",
    entry_points={
        "console_scripts": [
            "camera = g1_camera.node:main",
        ],
    },
)
