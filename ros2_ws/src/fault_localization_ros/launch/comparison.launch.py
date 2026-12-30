from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('fault_localization_ros'))
    online = LaunchConfiguration('online_config')
    wheel_dt = ParameterValue(LaunchConfiguration('wheel_dt'), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument('online_config'),
        DeclareLaunchArgument('wheel_dt', default_value='0.05'),
        DeclareLaunchArgument('baseline_config', default_value=str(share / 'config/robot_localization.yaml')),
        *[Node(package='fault_localization_ros', executable='estimator', name=name,
               parameters=[{'online_config': online, 'guarded': guarded,
                            'wheel_dt': wheel_dt, 'use_sim_time': True}])
          for name, guarded in [('original_estimator', False), ('guarded_estimator', True)]],
        Node(package='robot_localization', executable='ekf_node', name='robot_localization_baseline',
             parameters=[LaunchConfiguration('baseline_config')],
             remappings=[('odometry/filtered', '/estimates/robot_localization')]),
    ])
