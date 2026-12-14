from setuptools import find_packages, setup


package_name = "rm65b_simulation_adapter"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ww",
    maintainer_email="ww@example.com",
    description="Gazebo-only transport bridge for the RM65B deployment interface.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "deployed_sim_bridge = rm65b_simulation_adapter.sim_bridge:main",
        ],
    },
)
