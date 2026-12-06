from setuptools import setup

setup(
    name="roboat_autonomy",
    version="0.1.0",
    packages=["roboat_autonomy"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/roboat_autonomy"]),
        ("share/roboat_autonomy", ["package.xml"]),
    ],
    maintainer="Roboat maintainers",
    maintainer_email="repository@example.invalid",
    description="Thin ROS wrapper that runs Roboat's GPS-free mission state machine on a fixed-rate timer.",
    license="UNLICENSED",
    entry_points={"console_scripts": ["autonomy = roboat_autonomy.node:main"]},
)
