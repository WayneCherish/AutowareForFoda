from setuptools import find_packages, setup

package_name = "keyboard_speed_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/keyboard_speed.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="wayne",
    maintainer_email="wayne@example.com",
    description="键盘控速演示节点：limit 模式改外部限速，override 模式改写纵向控制指令",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "keyboard_speed_node = keyboard_speed_control.keyboard_speed_node:main",
        ],
    },
)
