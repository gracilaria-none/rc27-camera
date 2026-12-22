from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution as Join


def generate_launch_description():
    defaults = dict(mode='sim', source='detections', arm='fixed', start='R1',
                    config=Join([FindPackageShare('robocon_map'),'config','system.yaml']),
                    field=Join([FindPackageShare('robocon_map'),'config','field.yaml']))
    mapper = Node(package='robocon_map', executable='mapper', output='screen',
                  parameters=[{k:Arg(k) for k in defaults}])
    gui = Node(package='robocon_map', executable='dashboard', output='screen',
               parameters=[{'field':Arg('field')}],condition=IfCondition(Arg('gui')))
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v)
                              for k,v in dict(defaults,gui='true').items()]+[mapper,gui])
