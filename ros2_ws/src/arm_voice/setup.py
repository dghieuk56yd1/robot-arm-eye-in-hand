from setuptools import setup

package_name = "arm_voice"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dghieuk56yd1",
    maintainer_email="dghieuk56yd1@users.noreply.github.com",
    description="Vietnamese voice commands for the arm",
    license="MIT",
    entry_points={"console_scripts": [
        "voice = arm_voice.voice_node:main",
    ]},
)
