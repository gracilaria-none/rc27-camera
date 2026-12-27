"""Start a real detector or a detector with isolated simulated inputs."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_yaml = os.path.join(get_package_share_directory('grasp_detector_fast'),
                                'config', 'detector.yaml')
    sim = LaunchConfiguration('simulate')
    window = ParameterValue(LaunchConfiguration('show_window'), value_type=bool)
    scenario = ParameterValue(LaunchConfiguration('scenario'), value_type=str)
    config = LaunchConfiguration('config')
    simulated_inputs = {
        'color_topic': '/sim_camera/color',
        'depth_topic': '/sim_camera/depth',
        'lifted_topic': '/sim_camera/lifted',
    }

    def detector(condition, inputs):
        return Node(package='grasp_detector_fast', executable='detector',
                    name='grasp_detector', output='screen', condition=condition,
                    parameters=[config, {'show_window': window, **inputs}])

    return LaunchDescription([
        DeclareLaunchArgument('simulate', default_value='false',
                              description='Use synthetic camera and test-lift signals'),
        DeclareLaunchArgument('scenario', default_value='cycle',
                              description='Simulation scenario, e.g. mixed, miss, drop'),
        DeclareLaunchArgument('show_window', default_value='false',
                              description='Enable OpenCV debug window'),
        DeclareLaunchArgument('config', default_value=default_yaml,
                              description='Detector parameter YAML'),
        detector(UnlessCondition(sim), {}),
        detector(IfCondition(sim), simulated_inputs),
        Node(package='grasp_detector_fast', executable='sim_camera', name='sim_camera',
             condition=IfCondition(sim), output='screen', parameters=[{'scenario': scenario}]),
    ])
