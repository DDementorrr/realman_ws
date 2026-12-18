from setuptools import find_packages, setup


package_name = "inspection_core"
share = f"share/{package_name}"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (share, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy", "scipy"],
    zip_safe=True,
    maintainer="inspection",
    maintainer_email="inspection@example.com",
    description="ROS-independent inspection algorithms and execution contracts",
    license="Apache-2.0",
)
