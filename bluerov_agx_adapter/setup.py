from setuptools import find_packages, setup


package_name = "bluerov_agx_adapter"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", ["config/adapter.yaml"]),
        ("share/" + package_name + "/launch", ["launch/adapter.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Daniel Lindmark",
    maintainer_email="daniel.lindmark@algoryx.com",
    description="ROS adapter scaffold for the BlueROV2 Heavy AGX simulator",
    license="UNLICENSED",
    entry_points={
        "console_scripts": [
            "adapter_node = bluerov_agx_adapter.adapter_node:main",
        ],
    },
)
