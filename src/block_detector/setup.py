from setuptools import setup

package_name = "block_detector"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/detector.yaml"]),
        ("share/" + package_name + "/launch", ["launch/block_detector.launch.py"]),
        ("share/" + package_name + "/rviz", ["rviz/block_detector.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="lvhanrui",
    maintainer_email="lvhanrui@example.com",
    description="白色圆角长方体（充电器头）深度相机识别节点",
    license="MIT",
    entry_points={
        "console_scripts": [
            "block_detector = block_detector.detector_node:main",
        ],
    },
)
