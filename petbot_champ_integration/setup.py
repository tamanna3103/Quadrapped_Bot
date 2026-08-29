from glob import glob
import os
from setuptools import find_packages, setup

package_name = "petbot_champ_integration"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name]
        ),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py")
        ),
        (
            os.path.join("share", package_name, "config"),
            glob("config/*.yaml")
        ),
        (
            os.path.join("share", package_name, "urdf"),
            glob("urdf/*.xacro")
        )
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Tamanna",
    maintainer_email="tamanna@example.com",
    description="CHAMP command velocity integration for PetBot",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "champ_trajectory_bridge = petbot_champ_integration.champ_trajectory_bridge:main"
        ]
    }
)
