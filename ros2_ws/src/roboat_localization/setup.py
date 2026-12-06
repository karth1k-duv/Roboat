from setuptools import setup

setup(
    name="roboat_localization",
    version="0.1.0",
    packages=["roboat_localization"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/roboat_localization"]),
        ("share/roboat_localization", ["package.xml"]),
    ],
    maintainer="Roboat maintainers",
    maintainer_email="repository@example.invalid",
    description="Thin ROS wrapper that publishes Roboat's GPS-free local EKF estimate.",
    license="UNLICENSED",
    entry_points={"console_scripts": ["localization = roboat_localization.node:main"]},
)
