from glob import glob

from setuptools import setup

package_name = "mrta_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="elambarathi-C",
    maintainer_email="elambarathichidambaram@gmail.com",
    description="ROS 2 / Gazebo front end for multi-robot task allocation",
    license="MIT",
    entry_points={
        "console_scripts": [
            "allocator_node = mrta_ros.allocator_node:main",
            "make_world = mrta_ros.world_gen:main",
        ],
    },
)
