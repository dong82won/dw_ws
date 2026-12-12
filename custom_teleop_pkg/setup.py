import os
from glob import glob

from setuptools import find_packages, setup

package_name = "custom_teleop_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # 💡 아래 launch 및 config 설치 경로 2줄이 반드시 작성되어 있어야 합니다!
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="won",
    maintainer_email="2dongwon@gmail.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "custom_teleop_node = custom_teleop_pkg.custom_joy_teleop:main",
        ],
    },
)
