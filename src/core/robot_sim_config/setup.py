from setuptools import find_packages, setup


package_name = "robot_sim_config"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="MzKyle",
    maintainer_email="19862681939@163.com",
    description="Shared typed configuration and schema validation primitives for robot_sim.",
    license="Apache-2.0",
    tests_require=["pytest"],
)
