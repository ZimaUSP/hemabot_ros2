"""Inicializa o perfil selecionado em modo mock ou simulacao segura."""

import os
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro

from hema_bringup.config import ConfigError, load_robot_config


def _xacro_scalar(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if value is None:
        return ''
    return str(value)


def _description_path(config):
    description = config.profile.description
    package_share = Path(get_package_share_directory(description.package))
    xacro_path = package_share / description.xacro
    if not xacro_path.is_file():
        raise RuntimeError(f'Xacro do perfil nao encontrado no pacote: {xacro_path}')
    return package_share, xacro_path


def _mock_actions(config):
    _, xacro_path = _description_path(config)
    description = config.profile.description
    xacro_command = [FindExecutable(name='xacro'), ' ', str(xacro_path)]
    for name, value in sorted(description.mock_xacro_mappings.items()):
        xacro_command.extend([' ', f'{name}:={_xacro_scalar(value)}'])
    robot_description = ParameterValue(Command(xacro_command), value_type=str)
    parameters = [{
        'robot_description': robot_description,
        'use_sim_time': False,
    }]
    summary = (
        f'Perfil mock: robot={config.active_robot}, '
        f'description={description.package}/{description.xacro}, '
        f'backend={config.profile.drive.backend}. '
        'Motores e GPIO permanecem desativados.'
    )
    return [
        LogInfo(msg=summary),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=parameters,
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            output='screen',
            parameters=parameters,
        ),
    ]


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


def _simulation_actions(config):
    description_share, xacro_path = _description_path(config)
    simulation = config.profile.simulation
    world_share = Path(get_package_share_directory(simulation.world_package))
    world_path = world_share / simulation.world
    if not world_path.is_file():
        raise RuntimeError(f'mundo de simulacao nao encontrado: {world_path}')

    mappings = dict(simulation.xacro_mappings)
    if simulation.controller_file is not None:
        controller_path = description_share / simulation.controller_file
        if not controller_path.is_file():
            raise RuntimeError(
                f'arquivo de controladores nao encontrado: {controller_path}'
            )
        mappings['controllers_file'] = str(controller_path)
    description_xml = xacro.process_file(
        str(xacro_path),
        mappings={name: _xacro_scalar(value) for name, value in mappings.items()},
    ).toxml()
    # Comentarios livres podem quebrar o parser de parametros do plugin Classic.
    description_xml = ET.tostring(
        ET.fromstring(description_xml), encoding='unicode'
    )
    parameters = [{
        'robot_description': ParameterValue(description_xml, value_type=str),
        'use_sim_time': True,
    }]
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=parameters,
    )

    gazebo_share = Path(get_package_share_directory('gazebo_ros'))
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / 'launch' / 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': str(world_path),
            'gui': LaunchConfiguration('gui'),
            'pause': 'false',
            'verbose': 'true',
            'server_required': 'true',
        }.items(),
    )
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-entity', simulation.entity,
            '-topic', '/robot_description',
            '-z', str(simulation.spawn_z_m),
            '-timeout', '120',
        ],
    )

    controller_nodes = [
        Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[
                controller,
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '120',
                '--switch-timeout', '120',
            ],
        )
        for controller in simulation.controllers
    ]
    motion = config.profile.motion
    motion_gateway = Node(
        package='hema_bringup',
        executable='motion_gateway',
        name='motion_gateway',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'command_topic': motion.command_topic,
            'controller_command_topic': motion.controller_command_topic,
            'controller_odom_topic': motion.controller_odom_topic,
            'odom_topic': motion.odom_topic,
            'command_timeout_s': motion.command_timeout_s,
            'watchdog_rate_hz': motion.watchdog_rate_hz,
            'max_linear_m_s': motion.max_linear_m_s,
            'max_angular_rad_s': motion.max_angular_rad_s,
        }],
    )
    handlers = []
    previous = spawn
    previous_label = 'spawn da entidade'
    for controller, node in zip(simulation.controllers, controller_nodes):
        handlers.append(RegisterEventHandler(OnProcessExit(
            target_action=previous,
            on_exit=_continue_on_success([node], previous_label),
        )))
        previous = node
        previous_label = f'ativacao de {controller}'
    handlers.append(RegisterEventHandler(OnProcessExit(
        target_action=previous,
        on_exit=_continue_on_success([motion_gateway], previous_label),
    )))

    roots = {str(description_share.parent), str(world_share.parent)}
    inherited = os.environ.get('GAZEBO_MODEL_PATH', '')
    resource_path = os.pathsep.join(sorted(roots))
    if inherited:
        resource_path += os.pathsep + inherited
    summary = (
        f'Simulacao: robot={config.active_robot}, backend={simulation.backend}, '
        f'controllers={",".join(simulation.controllers)}, '
        f'command={motion.command_topic}, odom={motion.odom_topic}. '
        'Hardware fisico desativado.'
    )
    return [
        SetEnvironmentVariable(name='GAZEBO_MODEL_PATH', value=resource_path),
        *handlers,
        LogInfo(msg=summary),
        state_publisher,
        simulator,
        spawn,
    ]


def _launch_setup(context):
    config_path = LaunchConfiguration('config').perform(context)
    try:
        config = load_robot_config(config_path)
    except ConfigError as error:
        raise RuntimeError(f'configuracao recusada: {error}') from error
    if config.mode == 'mock':
        return _mock_actions(config)
    if config.mode == 'simulation':
        return _simulation_actions(config)
    raise RuntimeError(
        'mode=real ainda nao foi implementado no bringup comum. '
        'Nenhum hardware foi iniciado.'
    )


def generate_launch_description():
    """Cria o launch com configuracao externa, editavel sem recompilar."""
    default_config = os.environ.get('HEMA_ROBOT_CONFIG', 'robot_config.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=default_config,
            description='Caminho absoluto ou relativo para robot_config.yaml.',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Abre a interface grafica no modo simulation.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
