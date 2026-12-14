from setuptools import setup

package_name = 'nav2_local_baselines'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/launch', ['launch/baseline.launch.py']),
                  ('share/' + package_name + '/config', ['config/proposed.yaml', 'config/obstacle.yaml', 'config/obstacle_odom.yaml', 'config/obstacle_retimed_smoke.yaml', 'config/voxel.yaml', 'config/empty.yaml'])],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts': ['goal_runner = nav2_local_baselines.goal_runner:main',
                                        'mission_runner = nav2_local_baselines.mission_runner:main',
                                        'retime_cloud_smoke = nav2_local_baselines.retime_cloud_smoke:main',
                                        'empty_goal_test = nav2_local_baselines.empty_goal_test:main']})
