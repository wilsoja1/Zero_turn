from setuptools import find_packages, setup

package_name = "fastrak_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/fastrak_driver.launch.py"]),
        ("share/" + package_name + "/config", ["config/fastrak.yaml"]),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="FasTrak Robot Driver",
    maintainer_email="devnull@example.com",
    description="ROS 2 serial bridge for a seat-mounted FasTrak drive-by-wire alpha",
    license="MIT",
    entry_points={
        "console_scripts": [
            "driver_node = fastrak_control.driver_node:main",
        ],
    },
)
