from setuptools import find_packages, setup

package_name = "fleet_common"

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
    maintainer="Fleetwatch Maintainers",
    maintainer_email="fleetwatch@localhost",
    description="Topic names, QoS profiles, and status codes for Fleetwatch.",
    license="Apache-2.0",
)
