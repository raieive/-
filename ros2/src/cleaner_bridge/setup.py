from glob import glob

from setuptools import setup

setup(
    name="cleaner_bridge",
    version="0.1.0",
    packages=["cleaner_bridge"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/cleaner_bridge"]),
        ("share/cleaner_bridge", ["package.xml"]),
        ("share/cleaner_bridge/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["bridge = cleaner_bridge.node:main"]},
)
