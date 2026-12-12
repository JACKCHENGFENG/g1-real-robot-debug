"""Install the g1_teleop app.

Flat layout, same as the other packages here: the package is this directory,
so ``PYTHONPATH=src`` runs it without a build. ``g1_teleop`` talks to the robot
through ``unitree_sdk2py`` (CycloneDDS), not rclpy, so nothing here needs a ROS
graph -- but it does need ``third_party/unitree/unitree_sdk2_python`` on the
path, which ``scripts/run_g1_teleop.sh`` handles for you.
"""

from glob import glob

from setuptools import setup

PACKAGE = "g1_teleop"

setup(
    name=PACKAGE,
    version="0.1.0",
    description="Joint-level teleoperation for the Unitree G1 over CycloneDDS",
    license="Apache-2.0",
    packages=[PACKAGE],
    package_dir={PACKAGE: "."},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/docs", glob("docs/*")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="kailab0003",
    maintainer_email="kailab0003@example.com",
    entry_points={
        "console_scripts": [
            "g1_teleop = g1_teleop.app:main",
        ],
    },
)
