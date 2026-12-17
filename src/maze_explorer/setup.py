from glob import glob
from setuptools import find_packages, setup

setup(name='maze_explorer',version='0.6.2',packages=find_packages(),
      data_files=[('share/ament_index/resource_index/packages',['resource/maze_explorer']),
                  ('share/maze_explorer',['package.xml']),
                  ('share/maze_explorer/launch',glob('launch/*.launch.py')),
                  ('share/maze_explorer/config',glob('config/*')),
                  ('share/maze_explorer/levels',glob('levels/*.json'))],
      install_requires=['setuptools','numpy','scipy','scikit-image','networkx'],zip_safe=True,
      maintainer='Equipo TPR',maintainer_email='equipo@example.invalid',license='MIT',
      description='Exploración de laberintos con Cartographer y Nav2',
      entry_points={'console_scripts':['maze_mission = maze_explorer.mission:main','maze_to_sdf = maze_explorer.world_cli:main','maze_evaluator = maze_explorer.evaluator:main']})
