import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

# Node to inspect in RViz. '': ARUSSim as usual. 'slam': RViz with the SLAM layers
# (config/arussim_slam_rviz_config.rviz) and slam_visualization, from DRIVERLESS2
kNode = ''


def generate_launch_description():    
    
    if kNode not in ('', 'slam'):
        raise ValueError(f"Unknown kNode '{kNode}', options: '' or 'slam'")

    rviz_config_file = os.path.join(
        get_package_share_directory('arussim'),
        'config',
        'arussim_slam_rviz_config.rviz' if kNode == 'slam' else 'arussim_rviz_config.rviz'
    )
    
    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file]
        ),
        create_node(pkg='arussim',
                    exec='arussim_exec',
                    config='simulator_config.yaml'),
        create_node(pkg='arussim',
                    exec='sensors_exec',
                    config='sensors_config.yaml',
                    params=[os.path.join(get_package_share_directory('arussim'), 'config', 'simulator_config.yaml')]),
        create_node(pkg='arussim',
                    exec='supervisor_exec',
                    config='supervisor_config.yaml')
    ] + visualization_nodes(kNode))


def visualization_nodes(node):
    """
    @brief Nodes to inspect one node in RViz.
    @param node kNode: '' or 'slam'.
    @return slam_visualization for 'slam', none for ''.
    """
    if node == '':
        return []
    config_file = os.path.join(get_package_share_directory('visualization'),
                               'config', 'slam_visualization_config.yaml')
    return [
        Node(package='visualization',
             executable='slam_visualization_exec',
             name='slam_visualization',
             output='screen',
             parameters=[config_file]),
    ]
   

def create_node(pkg, config=None, exec=None, params=[]): 

    if config is None:
        config = pkg + "_config.yaml"
    if exec is None:
        exec = pkg + "_exec"

    package_share_directory = get_package_share_directory(pkg)
    config_file = os.path.join(package_share_directory, "config", config)

    return Node(
        package=pkg,
        executable=exec,
        name=pkg,
        output="screen",
        parameters=[config_file]+params
        )