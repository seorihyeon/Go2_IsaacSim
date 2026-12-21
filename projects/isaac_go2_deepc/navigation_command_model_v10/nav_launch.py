"""Only navigation nodes used by this isolated Go2 experiment."""
from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    names = ['planner_server', 'controller_server', 'bt_navigator']
    packages = ['nav2_planner', 'nav2_controller', 'nav2_bt_navigator']
    nodes = [Node(package=p, executable=n, name=n, output='screen',
                  parameters=[os.environ.get('NAV_PARAMS','/workspace/nav2.yaml')]) for p, n in zip(packages, names)]
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen',
                      parameters=[{'autostart': True, 'node_names': names,
                                   'bond_timeout': 15.0, 'use_sim_time': True}]))
    return LaunchDescription(nodes)
