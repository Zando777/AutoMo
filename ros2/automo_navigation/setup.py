from glob import glob

from setuptools import setup

pkg = "automo_navigation"
setup(
    name=pkg,
    version="0.1.0",
    packages=[pkg],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + pkg]),
        ("share/" + pkg, ["package.xml"]),
        ("share/" + pkg + "/config", glob("config/*.yaml")),
        ("share/" + pkg + "/launch", glob("launch/*.launch.py")),
        ("share/" + pkg + "/examples", glob("examples/*.yaml")),
    ],
    entry_points={
        "console_scripts": [
            "plan = automo_navigation.coverage:main",
            "survey = automo_navigation.survey:main",
            "mission = automo_navigation.mission:main",
        ]
    },
)
