from setuptools import find_packages, setup

package_name = "sim_ros"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="mini_av_sim",
    maintainer_email="mini_av_sim@example.com",
    description="mini_av_sim 的 ROS 2 节点：城市路网 sim_urban 与 RViz marker 适配",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_urban = sim_ros.urban_node:main",
        ]
    },
)
