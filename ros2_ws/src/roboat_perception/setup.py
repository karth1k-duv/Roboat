from setuptools import setup

setup(
    name="roboat_perception",
    version="0.1.0",
    packages=["roboat_perception"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/roboat_perception"]),
        ("share/roboat_perception", ["package.xml"]),
        ("share/roboat_perception/config", ["config/perception-ros.json"]),
    ],
    maintainer="Roboat maintainers",
    maintainer_email="repository@example.invalid",
    description="ROS image input and boat map output for Roboat perception.",
    license="UNLICENSED",
    entry_points={"console_scripts": ["perception = roboat_perception.node:main"]},
)
