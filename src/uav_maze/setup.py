from glob import glob

from setuptools import find_packages, setup

NAME = "uav_maze"
NODES = ("mission", "planner", "follower", "safety", "obstacle", "logger")

setup(
    name=NAME,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{NAME}"]),
        (f"share/{NAME}", ["package.xml"]),
        (f"share/{NAME}/launch", glob("launch/*.py")),
        (f"share/{NAME}/config", glob("config/*.yaml")),
        (f"share/{NAME}/config/scenarios", glob("config/scenarios/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Yurii Siasko",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        f"{node} = {NAME}.nodes.{node}_node:main" for node in NODES]},
)
