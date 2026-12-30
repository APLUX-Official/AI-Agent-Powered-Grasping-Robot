from setuptools import find_packages, setup

package_name = "openclaw_grasp_arm"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    package_data={"openclaw_grasp_arm.hightorque_robot": ["*.so"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="aidlux",
    maintainer_email="aidlux@example.com",
    description="Panthera 真机控制节点",
    license="MIT",
    entry_points={"console_scripts": ["arm_node = openclaw_grasp_arm.arm_node:main"]},
)
