from glob import glob

from setuptools import setup

package_name = "orchard_autonomy"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="orchard-rover",
    maintainer_email="noreply@example.com",
    description="Orchard rover phase 2 autonomy: LiDAR row following, weeder head servo, coverage planner, supervisor",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["autonomy_executive = orchard_autonomy.node:main",
                                      "plan_block = orchard_autonomy.planner:main"]},
)
