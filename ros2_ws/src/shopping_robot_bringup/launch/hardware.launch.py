"""Interface harness; no driver or motion producer is selected by default."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    share = get_package_share_directory('shopping_robot_bringup')
    gazebo = get_package_share_directory('shopping_robot_gazebo')
    time = LaunchConfiguration('use_sim_time')
    kinds = ('lidar', 'imu', 'base')
    actions = [DeclareLaunchArgument('use_sim_time', default_value='true'),
               DeclareLaunchArgument('headless', default_value='true')]
    for kind in kinds:
        actions.extend([
            DeclareLaunchArgument('use_real_'+kind, default_value='false', choices=['true', 'false']),
            DeclareLaunchArgument(kind+'_driver_package', default_value=''),
            DeclareLaunchArgument(kind+'_driver_launch', default_value=''),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                share+'/launch/'+kind+'_driver_placeholder.launch.py'),
                condition=IfCondition(LaunchConfiguration('use_real_'+kind)),
                launch_arguments={'driver_package': LaunchConfiguration(kind+'_driver_package'),
                                  'driver_launch': LaunchConfiguration(kind+'_driver_launch'),
                                  'use_sim_time': time}.items())])
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(gazebo+'/launch/sim.launch.py'),
        launch_arguments={'use_sim_time': time, 'headless': LaunchConfiguration('headless'),
                          'odom_source': 'ekf', 'fault_injection': 'false',
                          **{'use_real_'+kind: LaunchConfiguration('use_real_'+kind)
                             for kind in kinds}}.items()))
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(share+'/launch/mode_mux.launch.py'),
        launch_arguments={'use_mux': 'true', 'initial_mode': 'idle', 'use_sim_time': time}.items()))
    return LaunchDescription(actions)
