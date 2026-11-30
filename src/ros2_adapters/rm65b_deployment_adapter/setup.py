from setuptools import setup, find_packages
from glob import glob
setup(name='rm65b_deployment_adapter', version='0.1.0', packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages', ['resource/rm65b_deployment_adapter']),
                  ('share/rm65b_deployment_adapter', ['package.xml', 'README.md']),
                  ('share/rm65b_deployment_adapter/config', glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': [
          'deployed_sim_bridge = rm65b_deployment_adapter.sim_bridge:main']})
