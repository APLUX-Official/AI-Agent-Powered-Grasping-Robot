from glob import glob
from setuptools import find_packages, setup

package_name = "openclaw_grasp_bringup"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aidlux",
    maintainer_email="aidlux@example.com",
    description="OpenClaw 抓取系统 launch、配置与状态汇总",
    license="MIT",
    entry_points={"console_scripts": [
        "grasp_coordinator_node = openclaw_grasp_bringup.coordinator_node:main",
        "request_grasp = openclaw_grasp_bringup.request_grasp:main",
    ]},
)
