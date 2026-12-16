"""Ensaia o fluxo completo do Hemazao usando somente hardware em memoria."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def _continue_on_success(next_actions, label):
    def callback(event, _context):
        if event.returncode == 0:
            return next_actions
        reason = f'{label} falhou (codigo {event.returncode})'
        return [
            LogInfo(msg=f'ERROR: {reason}'),
            EmitEvent(event=Shutdown(reason=reason)),
        ]

    return callback


def _launch_setup(_context):
    description_share = Path(get_package_share_directory('hema_description'))
    xacro_path = description_share / 'urdf' / 'robot.urdf.xacro'
    controllers_path = (
        description_share / 'config' / 'controllers_hardware_fake.yaml'
    )
    if not xacro_path.is_file():
        raise RuntimeError(f'Xacro do Hemazao nao encontrado: {xacro_path}')
    if not controllers_path.is_file():
        raise RuntimeError(
            f'configuracao dos controladores nao encontrada: {controllers_path}'
        )

    description_xml = xacro.process_file(
        str(xacro_path),
        mappings={
            'backend': 'hardware_fake',
            'command_interface': 'velocity',
            'normalize_frames': 'true',
        },
    ).toxml()
    description_xml = ET.tostring(
        ET.fromstring(description_xml), encoding='unicode'
    )
    common_parameters = {
        'robot_description': ParameterValue(description_xml, value_type=str),
        'use_sim_time': False,
    }

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[common_parameters],
    )
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[str(controllers_path), common_parameters],
    )
    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--param-file', str(controllers_path),
            '--controller-manager-timeout', '30',
            '--switch-timeout', '30',
        ],
    )
    diff_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'diff_controller',
            '--controller-manager', '/controller_manager',
            '--param-file', str(controllers_path),
            '--controller-manager-timeout', '30',
            '--switch-timeout', '30',
        ],
    )
    motion_gateway = Node(
        package='hema_bringup',
        executable='motion_gateway',
        name='motion_gateway',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'command_topic': '/cmd_vel',
            'controller_command_topic': '/diff_controller/cmd_vel_unstamped',
            'controller_odom_topic': '/diff_controller/odom',
            'odom_topic': '/odom',
            'command_timeout_s': 0.5,
            'watchdog_rate_hz': 20.0,
            'max_linear_m_s': 0.2,
            'max_angular_rad_s': 0.6,
        }],
    )

    return [
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_spawner,
            on_exit=_continue_on_success(
                [diff_controller_spawner], 'joint_state_broadcaster'
            ),
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=diff_controller_spawner,
            on_exit=_continue_on_success(
                [motion_gateway], 'diff_controller'
            ),
        )),
        LogInfo(msg=(
            'Ensaio hardware_fake do Hemazao: /cmd_vel -> diff_controller -> '
            'hema_hardware. GPIO, PWM e motores fisicos permanecem desativados.'
        )),
        state_publisher,
        control_node,
        joint_state_spawner,
    ]


def generate_launch_description():
    """Cria o ensaio integrado sem Gazebo e sem hardware fisico."""
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
