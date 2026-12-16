"""Inicializa somente a descricao do perfil selecionado em modo mock."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from hema_bringup.config import ConfigError, load_robot_config


def _xacro_scalar(value):
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if value is None:
        return ''
    return str(value)


def _launch_setup(context):
    config_path = LaunchConfiguration('config').perform(context)
    try:
        config = load_robot_config(config_path)
    except ConfigError as error:
        raise RuntimeError(f'configuracao recusada: {error}') from error
    if config.mode != 'mock':
        raise RuntimeError(
            f'o launch atual implementa somente mode=mock; recebido {config.mode!r}. '
            'Nenhum hardware foi iniciado.'
        )

    description = config.profile.description
    # O validador ja proibe caminho absoluto e "..". Verifique o caminho antes de
    # resolver links: --symlink-install aponta o arquivo individual para a arvore fonte.
    package_share = Path(get_package_share_directory(description.package))
    xacro_path = package_share / description.xacro
    if not xacro_path.is_file():
        raise RuntimeError(f'Xacro do perfil nao encontrado no pacote: {xacro_path}')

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


def generate_launch_description():
    """Cria o launch com configuracao externa, editavel sem recompilar."""
    default_config = os.environ.get('HEMA_ROBOT_CONFIG', 'robot_config.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=default_config,
            description='Caminho absoluto ou relativo para robot_config.yaml.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
