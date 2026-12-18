from setuptools import find_packages, setup

package_name = "sim_core"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/config",
            [
                "config/scenario_urban_network.yaml",
                "config/vehicle_info.param.yaml",
            ],
        ),
    ],
    install_requires=["setuptools", "numpy", "PyYAML"],
    zip_safe=True,
    maintainer="mini_av_sim",
    maintainer_email="mini_av_sim@example.com",
    description="自研 mini 自动驾驶仿真核心：道路、感知、路径规划、控制与评估",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": []},
)
