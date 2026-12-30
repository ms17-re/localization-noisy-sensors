from setuptools import setup

setup(
    name='fault_localization_ros', version='0.2.0',
    packages=['fault_localization', 'localization'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/fault_localization_ros']),
                ('share/fault_localization_ros', ['package.xml']),
                ('share/fault_localization_ros/launch', ['launch/comparison.launch.py']),
                ('share/fault_localization_ros/config', ['config/robot_localization.yaml'])],
    install_requires=['setuptools'], zip_safe=False,
    entry_points={'console_scripts': ['estimator = fault_localization.ros_node:main',
                                      'write_input_bag = fault_localization.bag:main']},
)
