from setuptools import find_packages, setup

package_name = "drone_controller_py"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Krishsolders",
    maintainer_email="joshikrishna1310@gmail.com",
    description="Standalone Python rclpy 50 Hz PID flight controller for the modular quadcopter",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "pid_controller_py = drone_controller_py.pid_controller_py:main",
        ],
    },
)
