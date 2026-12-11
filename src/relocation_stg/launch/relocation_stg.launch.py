"""启动 relocation_stg_node，并根据参数文件中的 rviz.enable 控制是否启动 RViz2。"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _read_rviz_enable(params_file_path):
    """从 ROS 2 参数 YAML 中读取 rviz.enable，读取失败或未配置时返回 False。"""
    try:
        with open(params_file_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
    except OSError:
        return False

    node_params = data.get('relocation_stg_node', {}).get('ros__parameters', {})
    rviz_cfg = node_params.get('rviz', {})
    if isinstance(rviz_cfg, dict):
        return bool(rviz_cfg.get('enable', False))
    return False


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('relocation_stg')
    params_file_path = LaunchConfiguration('params_file').perform(context)
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'),
        value_type=bool,
    )

    actions = [
        Node(
            package='relocation_stg',
            executable='relocation_stg_node',
            name='relocation_stg_node',
            output='screen',
            parameters=[
                params_file_path,
                {'use_sim_time': use_sim_time},
            ],
        )
    ]

    if _read_rviz_enable(params_file_path):
        rviz_config_file = os.path.join(pkg_share, 'rviz', 'relocation_stg.rviz')
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='relocation_stg_rviz',
                arguments=['-d', rviz_config_file],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            )
        )

    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('relocation_stg')
    default_params_file = os.path.join(pkg_share, 'config', 'relocation_stg.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='relocation_stg_node 参数文件路径',
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='是否使用仿真时钟 /clock',
    )

    return LaunchDescription([
        params_file_arg,
        use_sim_time_arg,
        OpaqueFunction(function=_launch_setup),
    ])
