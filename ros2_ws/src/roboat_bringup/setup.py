from setuptools import setup

setup(
    name="roboat_bringup",
    version="0.1.0",
    packages=["roboat_bringup"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/roboat_bringup"]),
        ("share/roboat_bringup", ["package.xml"]),
        ("share/roboat_bringup/launch", ["launch/bringup.launch.py", "launch/record.launch.py"]),
    ],
    maintainer="Roboat maintainers",
    maintainer_email="repository@example.invalid",
    description="Bringup, optional driver launches and bag recording for Roboat.",
    license="UNLICENSED",
)
