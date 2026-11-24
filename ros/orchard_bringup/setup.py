from glob import glob

from setuptools import setup

package_name = "orchard_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="orchard-rover",
    maintainer_email="noreply@example.com",
    description="Orchard rover bringup: robot_description with ros2_control, controllers, smoke test (WBS G4)",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["smoke_test = orchard_bringup.smoke_test:main",
                                      "make_description = orchard_bringup.description:main"]},
)
