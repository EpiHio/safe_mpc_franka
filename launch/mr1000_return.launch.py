"""MR1000 MoveIt with no hardware drivers. Requires measured joint_states."""
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


def generate_launch_description():
    config = Path(get_package_share_directory('mr1000_franka_fr3_moveit_config'))
    base = Path(get_package_share_directory('mr1000_description'))
    urdf = xacro.process_file(str(base / 'urdf/robot.urdf.xacro'),
                              mappings={'hand': 'true', 'ros2_control': 'false'}).toxml()
    # Stationary-base return only. Retain wheel collision meshes and URDF origins.
    model = ET.fromstring(urdf)
    for joint in model.findall("./joint[@type='continuous']"):
        if joint.get('name') in {'wheel_LF_joint', 'wheel_LB_joint', 'wheel_RF_joint', 'wheel_RB_joint'}:
            joint.set('type', 'fixed')
    urdf = ET.tostring(model, encoding='unicode')
    srdf = xacro.process_file(str(config / 'srdf/fr3_arm.srdf.xacro'),
                              mappings={'hand': 'true', 'dual': 'true'})
    srdf.documentElement.setAttribute('name', model.attrib['name'])

    def load(name):
        return yaml.safe_load((config / 'config' / name).read_text())

    # Both arms are fixed to base_link, not separate floating roots.
    for joint in list(srdf.getElementsByTagName('virtual_joint')):
        joint.parentNode.removeChild(joint)
    description = {
        'robot_description': ParameterValue(urdf, value_type=str),
        'robot_description_semantic': ParameterValue(srdf.toxml(), value_type=str),
        'robot_description_kinematics': load('kinematics.yaml'),
    }
    pipeline = load('ompl_planning.yaml')
    pipeline.update(planning_plugin='ompl_interface/OMPLPlanner',
                    request_adapters='default_planner_request_adapters/AddTimeOptimalParameterization '
                                     'default_planner_request_adapters/ResolveConstraintFrames '
                                     'default_planner_request_adapters/FixWorkspaceBounds')
    # Only the right arm can be selected for trajectory execution.
    name = 'right_fr3/right_fr3_arm_controller'
    options = {
        'move_group': pipeline,
        'allow_trajectory_execution': ParameterValue(LaunchConfiguration('allow_execution'), value_type=bool),
        'moveit_manage_controllers': False,
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': [name], name: load('fr3_controllers.yaml')[name]},
        'publish_robot_description': True,
        'publish_robot_description_semantic': True,
        'publish_planning_scene': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'publish_geometry_updates': True,
    }
    inputs = {s: f'/{s}/franka/joint_states' for s in ('left_fr3', 'right_fr3')}
    inputs.update({s + '_gripper': f'/{s}_gripper/joint_states' for s in ('left_fr3', 'right_fr3')})
    remap = [('joint_states', '/return_joint_states')]
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in inputs.items()],
        Node(package='safe_mpc_franka', executable='return_states.py',
             parameters=[{k: LaunchConfiguration(k) for k in inputs}]),
        DeclareLaunchArgument('allow_execution', default_value='false', choices=['true', 'false']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             remappings=remap, parameters=[{'robot_description': description['robot_description']}]),
        Node(package='moveit_ros_move_group', executable='move_group',
             remappings=remap, parameters=[description, options], output='screen'),
    ])
