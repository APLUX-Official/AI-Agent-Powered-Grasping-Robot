from setuptools import find_packages, setup

package_name = "openclaw_grasp_camera"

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
    description="Aurora930 RGB-D 标准化节点",
    license="MIT",
    entry_points={"console_scripts": ["camera_node = openclaw_grasp_camera.camera_node:main"]},
)
