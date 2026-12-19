"""Install the pure-Python G1 domain model shared by the robot packages."""

from glob import glob

from setuptools import setup

PACKAGE = "g1_core"

setup(
    name=PACKAGE,
    version="0.1.0",
    description="Shared RobotModel, SafetyProfile and artifact helpers for the G1 workspace",
    license="Apache-2.0",
    packages=[PACKAGE],
    package_dir={PACKAGE: "."},
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="kailab0003",
    maintainer_email="kailab0003@example.com",
)
