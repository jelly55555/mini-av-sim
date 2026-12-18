from setuptools import find_packages, setup

package_name = "awsim_chain"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/awsim_chain.yaml"]),
        ("share/" + package_name + "/launch", ["launch/awsim_chain.launch.py"]),
        ("share/" + package_name + "/rviz", ["rviz/awsim_camera.rviz"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="mini_av_sim",
    maintainer_email="mini_av_sim@example.com",
    description="自建 AWSIM 连通链路：自研 Lanelet2 路线/车道跟随/控制 + 自建 AWSIM I/O 桥",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "awsim_bridge = awsim_chain.bridge_node:main",
            "awsim_planning = awsim_chain.planning_node:main",
            "awsim_actor_visual = awsim_chain.actor_visual_node:main",
            "awsim_control = awsim_chain.control_node:main",
        ]
    },
)
