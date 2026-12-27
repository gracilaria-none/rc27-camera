from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution as Join


def generate_launch_description():
    defaults = dict(mode='sim', source='detections', arm='fixed', start='R1', camera_prefix='',
                    config=Join([FindPackageShare('robocon_map_v4'),'config','system.yaml']),
                    field=Join([FindPackageShare('robocon_map_v4'),'config','field.yaml']))
    map_name = Arg('map_node')
    mapper = Node(package='robocon_map_v4', executable='mapper', name=map_name, output='screen',
                  parameters=[{k:Arg(k) for k in defaults}])
    gui = Node(package='robocon_map_v4', executable='dashboard', output='screen',
               parameters=[{'field':Arg('field'), 'map_node':map_name}],condition=IfCondition(Arg('gui')))
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v)
                              for k,v in dict(defaults,gui='true').items()]+[
        DeclareLaunchArgument('map_node', default_value='robocon_map_v3',
                              choices=['robocon_map_v3', 'robocon_map_v4', 'robocon_map_v2']), mapper,gui])
