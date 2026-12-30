from setuptools import find_packages, setup

package_name = "openclaw_grasp_calibration"

setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name, ["calibration.html"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="aidlux",
    maintainer_email="aidlux@example.com",
    description="15 点 TCP 触碰法眼在手外标定节点",
    license="MIT",
    entry_points={"console_scripts": ["calibration_node = openclaw_grasp_calibration.calibration_node:main"]},
)
