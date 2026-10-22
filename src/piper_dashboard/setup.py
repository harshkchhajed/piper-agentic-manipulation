import os
from glob import glob
from setuptools import find_packages, setup

package_name = "piper_dashboard"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "static"), glob("piper_dashboard/static/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Harsh Chhajed",
    maintainer_email="harshchhajed302002@gmail.com",
    description="Web dashboard for PiPER capture, control, replay and ITV.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "dashboard = piper_dashboard.server:main",
        ],
    },
)
