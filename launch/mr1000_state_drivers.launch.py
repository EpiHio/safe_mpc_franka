"""Connect both real FR3s and grippers for measured feedback, without arm trajectory controllers."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def drivers(context):
    descriptions = Path(get_package_share_directory('franka_description')) / 'robots'
    configs = Path(get_package_share_directory('mr1000_franka_fr3_moveit_config')) / 'config'
    gripper = Path(get_package_share_directory('franka_gripper')) / 'config/franka_gripper_node.yaml'
    ips = {side: LaunchConfiguration(side + '_ip').perform(context).strip()
           for side in ('left', 'right')}
    if not all(ips.values()) or ips['left'] == ips['right']:
        raise ValueError('Expected distinct left and right robot addresses')
    nodes = []
    for side, ip in ips.items():
        arm = side + '_fr3'
        description = xacro.process_file(
            str(descriptions / arm / f'{arm}.urdf.xacro'),
            mappings={'arm_id': arm, 'robot_ip': ip, 'ros2_control': 'true',
                      'hand': 'true', 'use_fake_hardware': 'false',
                      'fake_sensor_commands': 'false'}).toxml()
        nodes.append(Node(
            package='controller_manager', executable='ros2_control_node', namespace=arm,
            parameters=[str(configs / f'{arm}_ros_controllers.yaml'),
                        {'robot_description': ParameterValue(description, value_type=str),
                         'load_gripper': True}],
            remappings=[('joint_states', 'franka/joint_states')],
            output='screen', on_exit=Shutdown()))
        for broadcaster in ('joint_state_broadcaster', 'franka_robot_state_broadcaster'):
            nodes.append(Node(
                package='controller_manager', executable='spawner', namespace=arm,
                arguments=[broadcaster, '--controller-manager', f'/{arm}/controller_manager',
                           '--controller-manager-timeout', '30'], output='screen'))
        # The driver publishes ~/joint_states. Make the output match return_states.TOPICS.
        nodes.append(Node(
            package='franka_gripper', executable='franka_gripper_node',
            namespace=arm + '_gripper', name='franka_gripper',
            parameters=[str(gripper), {'robot_ip': ip, 'joint_names': [
                f'{arm}_finger_joint1', f'{arm}_finger_joint2']}],
            remappings=[('~/joint_states', 'joint_states')], output='screen',
            on_exit=Shutdown()))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('left_ip', default_value='192.168.60.60'),
        DeclareLaunchArgument('right_ip', default_value='192.168.61.61'),
        OpaqueFunction(function=drivers),
    ])
