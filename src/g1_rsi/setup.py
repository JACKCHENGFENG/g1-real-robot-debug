"""Install the pure-Python P0 RSI experience/evaluation helpers."""

from setuptools import setup

PACKAGE = "g1_rsi"

setup(
    name=PACKAGE,
    version="0.1.0",
    description="P0 Episode/golden-scenario/scorecard helpers for bounded RSI",
    license="Apache-2.0",
    packages=[PACKAGE, f"{PACKAGE}.test"],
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
