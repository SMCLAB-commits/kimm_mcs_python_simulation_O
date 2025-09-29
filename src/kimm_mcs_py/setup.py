from setuptools import setup, find_packages
import os
from glob import glob

package_name = "kimm_mcs_py"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
    ],
    install_requires=["setuptools", "transforms3d>=0"],
    zip_safe=True,
    maintainer="jaehun_Lee",
    maintainer_email="jhun1127@smail.kongju.ac.kr",
    description="Python port of kimm_mcs C++ ROS2 package",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": ["kimm_mcs_node = kimm_mcs_py.kimm_mcs_node:main"],
    },
)
