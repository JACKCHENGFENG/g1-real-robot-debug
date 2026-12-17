"""Install the g1_agent robot-agent layer.

The package uses the same flat layout as the other workspace packages, with
plain subordinate packages for the agent layers. Running from the checkout
needs no build:

    PYTHONPATH=src python3 -m g1_agent tools

After ``colcon build`` the same entry point is available as ``g1_agent``.
"""

from glob import glob

from setuptools import setup

PACKAGE = "g1_agent"
SUBPACKAGES = (
    "runtime",
    "tools",
    "skills",
    "safety",
    "world",
    "memory",
)

setup(
    name=PACKAGE,
    version="0.1.0",
    description="Safe read-first robot-agent layer for the Unitree G1",
    license="Apache-2.0",
    packages=[PACKAGE] + [f"{PACKAGE}.{name}" for name in SUBPACKAGES],
    package_dir={
        PACKAGE: ".",
        **{f"{PACKAGE}.{name}": name for name in SUBPACKAGES},
    },
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "jsonschema", "pyyaml"],
    zip_safe=True,
    maintainer="kailab0003",
    maintainer_email="kailab0003@example.com",
    entry_points={
        "console_scripts": [
            "g1_agent = g1_agent.cli:main",
        ],
    },
)
