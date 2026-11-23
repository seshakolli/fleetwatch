from setuptools import find_packages, setup

package_name = "fleet_monitor"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"fleet_monitor": ["dashboard.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Fleetwatch Maintainers",
    maintainer_email="fleetwatch@localhost",
    description="Fleet monitor, alert rules, and operator view for Fleetwatch.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "monitor = fleet_monitor.monitor_node:main",
            "dashboard = fleet_monitor.dashboard_node:main",
            "fleet_status = fleet_monitor.status_cli:main",
        ],
    },
)
