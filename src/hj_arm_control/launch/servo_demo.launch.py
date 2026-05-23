import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
def load_yaml(package_name, file_path):
    """辅助函数：用于读取 YAML 配置文件"""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None

def generate_launch_description():
    control_pkg = get_package_share_directory('hj_arm_control')
    
    description_pkg = get_package_share_directory('hj_arm')
    moveit_config_pkg = get_package_share_directory('hj_arm_moveit_config')

    urdf_file = os.path.join(description_pkg, 'urdf', 'hj_arm.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc_string = f.read()
    robot_description = {'robot_description': robot_desc_string}

    # 读取 SRDF (Semantic Description - 包含规划组和免碰矩阵)
    srdf_file = os.path.join(moveit_config_pkg, 'config', 'hj_arm.srdf')
    with open(srdf_file, 'r') as f:
        robot_semantic_string = f.read()
    robot_description_semantic = {'robot_description_semantic': robot_semantic_string}


    kinematics_yaml = load_yaml('hj_arm_moveit_config', 'config/kinematics.yaml')
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    servo_yaml = load_yaml('hj_arm_control', 'config/servo_hj_arm.yaml')
    servo_params = {'moveit_servo': servo_yaml if servo_yaml is not None else {}}


    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    rviz_config_file = os.path.join(moveit_config_pkg, 'config', 'moveit_empty.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
        ]
    )

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        name='servo_node',
        output='screen',
        arguments=[
            '--ros-args',
            '--log-level', 'moveit_servo:=debug',
            '--log-level', 'moveit_ros:=info',
            '--log-level', 'rcl:=warn',
        ],
        parameters=[
            servo_params,
            robot_description,
            robot_description_semantic,
            robot_description_kinematics
        ]
    )

    serial_bridge_node = Node(
        package='hj_arm_control',
        executable='serial_servo',
        name='serial_servo',
        output='screen',
        parameters=[{
            # 遥控器等：常见为 ttyUSB*；若已安装 udev 规则可改为 /dev/serial_tc
            'serial_port': '/dev/serial_tc',
            'baudrate': 921600,
            'twist_topic': '/servo_node/delta_twist_cmds',
            'command_frame': 'base_link',
            'position_scale': 0.007,
            'linear_gain': 0.10,
            'angular_gain': 0.8,
            'weak_orientation_mode': True,
            'weak_orientation_scale': 0.6,
            'linear_deadband_mps': 0.001,
            'angular_deadband_rps': 0.05,
        }]
    )

    adapter_node = Node(
        package='hj_arm_control',
        executable='servo_joint_state',
        name='servo_joint',
        output='screen'
    )

    start_servo = TimerAction(
        period=2.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'service', 'call',
                    '/servo_node/start_servo',
                    'std_srvs/srv/Trigger',
                    '{}',
                ],
                output='screen',
                shell=False,
            )
        ],
    )

    serial_dm_node = Node(
        package='hj_arm_control',
        executable='serial_dm',
        name='serial_dm',
        output='screen',
        parameters=[{
            # DM 电机侧：常见为 ttyACM*；若已安装 udev 规则可改为 /dev/serial_dm
            'serial_port': '/dev/serial_dm',
        }]
    )

    return LaunchDescription([
        rsp_node,
        rviz_node,
        servo_node,
        serial_bridge_node,
        adapter_node,
        start_servo,
        serial_dm_node,
    ])