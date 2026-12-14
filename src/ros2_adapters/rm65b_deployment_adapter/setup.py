from glob import glob

from setuptools import find_packages, setup


package_name = "rm65b_deployment_adapter"


setup(
      name=package_name,
      version="0.1.0",
      packages=find_packages(),
      data_files=[
          ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
          (f"share/{package_name}", ["package.xml", "README.md"]),
          (f"share/{package_name}/config", glob("config/*")),
      ],
      install_requires=["setuptools"],
      zip_safe=True,
      maintainer="ww",
      maintainer_email="ww@example.com",
      description="Shared RM65B deployment units and command contract.",
      license="Apache-2.0",
)
from glob import glob
setup(name='rm65b_deployment_adapter', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/rm65b_deployment_adapter']),
                  ('share/rm65b_deployment_adapter', ['package.xml', 'README.md']),
                  ('share/rm65b_deployment_adapter/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': []})
