from glob import glob

from setuptools import find_packages, setup

package_name = "autoware_auto_e2e"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.xml")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="AutoE2E v1.0 node for Autoware",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "auto_e2e_node = autoware_auto_e2e.node:main",
            "fake_inputs = autoware_auto_e2e.fake_inputs:main",
        ],
    },
)
