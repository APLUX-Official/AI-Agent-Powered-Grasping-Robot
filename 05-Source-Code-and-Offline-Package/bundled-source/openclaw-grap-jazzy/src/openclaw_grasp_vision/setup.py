from setuptools import find_packages, setup

package_name = "openclaw_grasp_vision"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aidlux",
    maintainer_email="aidlux@example.com",
    description="离线视觉定位和抓取规划节点",
    license="MIT",
    entry_points={"console_scripts": ["vision_node = openclaw_grasp_vision.vision_node:main"]},
)
