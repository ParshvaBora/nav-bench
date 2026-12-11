from glob import glob

from setuptools import find_packages, setup

package_name = "nav_bench"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config/controllers", glob("config/controllers/*.yaml")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        ("share/" + package_name + "/maps", glob("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Parshva Bora",
    description="Seeded, repeatable benchmark of Nav2 controllers.",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "scenario_runner = nav_bench.scenario_runner:main",
            "walker_mover = nav_bench.walker_mover:main",
            "showcase_camera = nav_bench.showcase_camera:main",
            "showcase_recorder = nav_bench.showcase_recorder:main",
        ],
    },
)
