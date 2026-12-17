"""Install the g1_moveit nodes, launch files and MoveIt configuration.

Flat layout, same as ``g1_camera``: the package is this directory, so
``PYTHONPATH=src`` is enough to run the nodes without building anything.

    PYTHONPATH=src python3 -m g1_moveit.state_bridge --dof 29
    PYTHONPATH=src python3 -m g1_moveit.execute_plan --delta left_elbow_joint=0.10

After ``colcon build`` the same modules are reachable through ``ros2 run`` and
the launch/config/rviz files are installed into the package share directory.
"""

from glob import glob

from setuptools import setup

PACKAGE = "g1_moveit"

setup(
    name=PACKAGE,
    version="0.1.0",
    description="MoveIt2 integration for the Unitree G1 29-DoF humanoid",
    license="Apache-2.0",
    packages=[PACKAGE],
    package_dir={PACKAGE: "."},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.launch.py")),
        (f"share/{PACKAGE}/config", glob("config/*.yaml") + glob("config/*.srdf")),
        (f"share/{PACKAGE}/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "numpy", "pyyaml"],
    zip_safe=True,
    maintainer="kailab0003",
    maintainer_email="kailab0003@example.com",
    entry_points={
        "console_scripts": [
            "state_bridge = g1_moveit.state_bridge:main",
            "trajectory = g1_moveit.trajectory:main",
            "execute_plan = g1_moveit.execute_plan:main",
            "run_staged_plan = g1_moveit.staged_executor:main",
            "run_live_grasp = g1_moveit.live_grasp:main",
            "arm_sdk_smoke_test = g1_moveit.arm_sdk_smoke_test:main",
            "hand_bridge = g1_moveit.hand_bridge:main",
        ],
    },
)
