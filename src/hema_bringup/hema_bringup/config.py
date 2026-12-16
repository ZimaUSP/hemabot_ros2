"""Carregamento e validacao do perfil selecionado para os robos Hema."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path, PurePosixPath, PureWindowsPath
import re
from typing import Any, Mapping

import yaml


SUPPORTED_SCHEMA_VERSION = 1
SUPPORTED_MODES = frozenset({'mock', 'simulation', 'real'})
SUPPORTED_CALIBRATION_STATES = frozenset({'pending', 'validated'})
ROOT_KEYS = frozenset({'schema_version', 'active_robot', 'mode', 'robots'})
PROFILE_KEYS = frozenset({
    'description', 'geometry', 'drive', 'readiness', 'motion', 'simulation'
})
DRIVE_KEYS = frozenset({
    'backend', 'logic_package', 'hardware_plugin', 'pulses_per_wheel_rev',
    'control_rate_hz', 'calibration_status', 'gpio', 'electrical',
})
TOPIC_PATTERN = re.compile(
    r'^/[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*$'
)


class ConfigError(ValueError):
    """Erro de configuracao que deve impedir a inicializacao do robo."""


@dataclass(frozen=True)
class DescriptionConfig:
    """Descricao Xacro usada pelo perfil selecionado."""

    package: str
    xacro: str
    mock_xacro_mappings: Mapping[str, Any]


@dataclass(frozen=True)
class GeometryConfig:
    """Geometria efetiva usada pelo controle diferencial."""

    wheel_radius_m: float
    wheel_separation_m: float
    source: str


@dataclass(frozen=True)
class DriveConfig:
    """Identificacao e parametros basicos do acionamento."""

    backend: str
    logic_package: str
    hardware_plugin: str | None
    pulses_per_wheel_rev: int
    control_rate_hz: float
    calibration_status: str
    gpio: Mapping[str, int]
    electrical: Mapping[str, Any]


@dataclass(frozen=True)
class ReadinessConfig:
    """Estado de liberacao do perfil para operacao real."""

    real: bool
    blockers: tuple[str, ...]


@dataclass(frozen=True)
class MotionConfig:
    """Contrato externo e limites de movimento do perfil."""

    command_topic: str
    controller_command_topic: str
    controller_odom_topic: str
    odom_topic: str
    command_timeout_s: float
    watchdog_rate_hz: float
    max_linear_m_s: float
    max_angular_rad_s: float


@dataclass(frozen=True)
class SimulationConfig:
    """Recursos e argumentos usados pela simulacao Gazebo do perfil."""

    backend: str
    world_package: str
    world: str
    entity: str
    spawn_z_m: float
    controller_file: str | None
    controllers: tuple[str, ...]
    xacro_mappings: Mapping[str, Any]


@dataclass(frozen=True)
class RobotProfile:
    """Perfil completamente validado de um robo."""

    name: str
    description: DescriptionConfig
    geometry: GeometryConfig
    drive: DriveConfig
    readiness: ReadinessConfig
    motion: MotionConfig
    simulation: SimulationConfig


@dataclass(frozen=True)
class RobotConfig:
    """Configuracao resolvida para uma unica inicializacao."""

    schema_version: int
    active_robot: str
    mode: str
    profile: RobotProfile
    source_path: Path


def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigError(f'{path} deve ser um mapa')
    return value


def _required(mapping: Mapping[str, Any], key: str, path: str) -> Any:
    if key not in mapping:
        raise ConfigError(f'campo obrigatorio ausente: {path}.{key}')
    return mapping[key]


def _nonempty_string(value: Any, path: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigError(f'{path} deve ser texto nao vazio')
    return value.strip()


def _positive_number(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f'{path} deve ser numerico')
    result = float(value)
    if not result > 0.0 or result == float('inf'):
        raise ConfigError(f'{path} deve ser finito e positivo')
    return result


def _non_negative_number(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f'{path} deve ser numerico')
    result = float(value)
    if result < 0.0 or result in (float('inf'), float('-inf')) or result != result:
        raise ConfigError(f'{path} deve ser finito e nao negativo')
    return result


def _positive_integer(value: Any, path: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ConfigError(f'{path} deve ser inteiro positivo')
    return value


def _relative_path(value: Any, path: str) -> str:
    result = _nonempty_string(value, path)
    posix_candidate = PurePosixPath(result.replace('\\', '/'))
    windows_candidate = PureWindowsPath(result)
    if (
        posix_candidate.is_absolute()
        or windows_candidate.is_absolute()
        or '..' in posix_candidate.parts
        or '..' in windows_candidate.parts
    ):
        raise ConfigError(f'{path} deve ser relativo ao pacote e nao pode conter ..')
    return posix_candidate.as_posix()


def _absolute_topic(value: Any, path: str) -> str:
    result = _nonempty_string(value, path)
    if not TOPIC_PATTERN.fullmatch(result):
        raise ConfigError(
            f'{path} deve ser um topico ROS absoluto sem remapeamentos privados'
        )
    return result


def _validate_gpio(value: Any, path: str) -> Mapping[str, int]:
    gpios = _mapping(value, path)
    normalized: dict[str, int] = {}
    used: dict[int, str] = {}
    for name, pin in gpios.items():
        signal = _nonempty_string(name, f'{path}.<sinal>')
        if isinstance(pin, bool) or not isinstance(pin, int) or not 0 <= pin <= 27:
            raise ConfigError(f'{path}.{signal} deve ser um GPIO BCM entre 0 e 27')
        if pin in used:
            raise ConfigError(
                f'GPIO BCM {pin} repetido em {path}.{used[pin]} e {path}.{signal}'
            )
        used[pin] = signal
        normalized[signal] = pin
    return normalized


def _validate_description(value: Any, path: str) -> DescriptionConfig:
    description = _mapping(value, path)
    mappings = _validate_scalar_mappings(
        description.get('mock_xacro_mappings', {}),
        f'{path}.mock_xacro_mappings',
    )
    return DescriptionConfig(
        package=_nonempty_string(_required(description, 'package', path), f'{path}.package'),
        xacro=_relative_path(_required(description, 'xacro', path), f'{path}.xacro'),
        mock_xacro_mappings=dict(mappings),
    )


def _validate_geometry(value: Any, path: str) -> GeometryConfig:
    geometry = _mapping(value, path)
    return GeometryConfig(
        wheel_radius_m=_positive_number(
            _required(geometry, 'effective_wheel_radius_m', path),
            f'{path}.effective_wheel_radius_m',
        ),
        wheel_separation_m=_positive_number(
            _required(geometry, 'effective_wheel_separation_m', path),
            f'{path}.effective_wheel_separation_m',
        ),
        source=_nonempty_string(_required(geometry, 'source', path), f'{path}.source'),
    )


def _validate_drive(value: Any, path: str) -> DriveConfig:
    drive = _mapping(value, path)
    unknown = set(drive) - DRIVE_KEYS
    if unknown:
        raise ConfigError(f'chaves desconhecidas em {path}: {", ".join(sorted(unknown))}')
    calibration_status = _nonempty_string(
        _required(drive, 'calibration_status', path),
        f'{path}.calibration_status',
    )
    if calibration_status not in SUPPORTED_CALIBRATION_STATES:
        allowed = ', '.join(sorted(SUPPORTED_CALIBRATION_STATES))
        raise ConfigError(f'{path}.calibration_status deve ser um de: {allowed}')
    raw_hardware_plugin = drive.get('hardware_plugin')
    hardware_plugin = None
    if raw_hardware_plugin is not None:
        hardware_plugin = _nonempty_string(
            raw_hardware_plugin, f'{path}.hardware_plugin'
        )
    return DriveConfig(
        backend=_nonempty_string(_required(drive, 'backend', path), f'{path}.backend'),
        logic_package=_nonempty_string(
            _required(drive, 'logic_package', path), f'{path}.logic_package'
        ),
        hardware_plugin=hardware_plugin,
        pulses_per_wheel_rev=_positive_integer(
            _required(drive, 'pulses_per_wheel_rev', path),
            f'{path}.pulses_per_wheel_rev',
        ),
        control_rate_hz=_positive_number(
            _required(drive, 'control_rate_hz', path),
            f'{path}.control_rate_hz',
        ),
        calibration_status=calibration_status,
        gpio=_validate_gpio(drive.get('gpio', {}), f'{path}.gpio'),
        electrical=dict(_mapping(drive.get('electrical', {}), f'{path}.electrical')),
    )


def _validate_readiness(value: Any, path: str) -> ReadinessConfig:
    readiness = _mapping(value, path)
    real = _required(readiness, 'real', path)
    if not isinstance(real, bool):
        raise ConfigError(f'{path}.real deve ser booleano')
    raw_blockers = readiness.get('blockers', [])
    if not isinstance(raw_blockers, list):
        raise ConfigError(f'{path}.blockers deve ser uma lista')
    blockers = tuple(
        _nonempty_string(blocker, f'{path}.blockers[{index}]')
        for index, blocker in enumerate(raw_blockers)
    )
    if not real and not blockers:
        raise ConfigError(f'{path}.blockers deve explicar por que o modo real esta bloqueado')
    return ReadinessConfig(real=real, blockers=blockers)


def _validate_motion(value: Any, path: str) -> MotionConfig:
    motion = _mapping(value, path)
    command_topic = _absolute_topic(
        _required(motion, 'command_topic', path), f'{path}.command_topic'
    )
    controller_command_topic = _absolute_topic(
        _required(motion, 'controller_command_topic', path),
        f'{path}.controller_command_topic',
    )
    controller_odom_topic = _absolute_topic(
        _required(motion, 'controller_odom_topic', path),
        f'{path}.controller_odom_topic',
    )
    odom_topic = _absolute_topic(
        _required(motion, 'odom_topic', path), f'{path}.odom_topic'
    )
    if command_topic == controller_command_topic:
        raise ConfigError(f'{path} criaria um ciclo no encaminhamento de comando')
    if controller_odom_topic == odom_topic:
        raise ConfigError(f'{path} criaria um ciclo no encaminhamento de odometria')
    timeout = _positive_number(
        _required(motion, 'command_timeout_s', path),
        f'{path}.command_timeout_s',
    )
    watchdog_rate = _positive_number(
        _required(motion, 'watchdog_rate_hz', path),
        f'{path}.watchdog_rate_hz',
    )
    if watchdog_rate * timeout < 2.0:
        raise ConfigError(
            f'{path}.watchdog_rate_hz deve verificar ao menos duas vezes por timeout'
        )
    return MotionConfig(
        command_topic=command_topic,
        controller_command_topic=controller_command_topic,
        controller_odom_topic=controller_odom_topic,
        odom_topic=odom_topic,
        command_timeout_s=timeout,
        watchdog_rate_hz=watchdog_rate,
        max_linear_m_s=_positive_number(
            _required(motion, 'max_linear_m_s', path),
            f'{path}.max_linear_m_s',
        ),
        max_angular_rad_s=_positive_number(
            _required(motion, 'max_angular_rad_s', path),
            f'{path}.max_angular_rad_s',
        ),
    )


def _validate_scalar_mappings(value: Any, path: str) -> Mapping[str, Any]:
    mappings = _mapping(value, path)
    normalized = {}
    for name, mapping_value in mappings.items():
        key = _nonempty_string(name, f'{path}.<chave>')
        if mapping_value is not None and not isinstance(
            mapping_value, (str, int, float, bool)
        ):
            raise ConfigError(f'{path}.{key} deve ser um valor escalar')
        normalized[key] = mapping_value
    return normalized


def _validate_simulation(value: Any, path: str) -> SimulationConfig:
    simulation = _mapping(value, path)
    backend = _nonempty_string(
        _required(simulation, 'backend', path), f'{path}.backend'
    )
    if backend != 'classic':
        raise ConfigError(
            f'{path}.backend={backend!r} ainda nao e suportado; use classic'
        )
    raw_controllers = _required(simulation, 'controllers', path)
    if not isinstance(raw_controllers, list) or not raw_controllers:
        raise ConfigError(f'{path}.controllers deve ser uma lista nao vazia')
    controllers = tuple(
        _nonempty_string(controller, f'{path}.controllers[{index}]')
        for index, controller in enumerate(raw_controllers)
    )
    if len(set(controllers)) != len(controllers):
        raise ConfigError(f'{path}.controllers nao pode conter nomes repetidos')
    raw_controller_file = simulation.get('controller_file')
    controller_file = None
    if raw_controller_file is not None:
        controller_file = _relative_path(
            raw_controller_file, f'{path}.controller_file'
        )
    return SimulationConfig(
        backend=backend,
        world_package=_nonempty_string(
            _required(simulation, 'world_package', path), f'{path}.world_package'
        ),
        world=_relative_path(_required(simulation, 'world', path), f'{path}.world'),
        entity=_nonempty_string(
            _required(simulation, 'entity', path), f'{path}.entity'
        ),
        spawn_z_m=_non_negative_number(
            _required(simulation, 'spawn_z_m', path), f'{path}.spawn_z_m'
        ),
        controller_file=controller_file,
        controllers=controllers,
        xacro_mappings=_validate_scalar_mappings(
            simulation.get('xacro_mappings', {}), f'{path}.xacro_mappings'
        ),
    )


def _validate_profile(name: str, value: Any, path: str) -> RobotProfile:
    profile = _mapping(value, path)
    unknown = set(profile) - PROFILE_KEYS
    if unknown:
        raise ConfigError(f'chaves desconhecidas em {path}: {", ".join(sorted(unknown))}')
    return RobotProfile(
        name=name,
        description=_validate_description(
            _required(profile, 'description', path), f'{path}.description'
        ),
        geometry=_validate_geometry(
            _required(profile, 'geometry', path), f'{path}.geometry'
        ),
        drive=_validate_drive(_required(profile, 'drive', path), f'{path}.drive'),
        readiness=_validate_readiness(
            _required(profile, 'readiness', path), f'{path}.readiness'
        ),
        motion=_validate_motion(
            _required(profile, 'motion', path), f'{path}.motion'
        ),
        simulation=_validate_simulation(
            _required(profile, 'simulation', path), f'{path}.simulation'
        ),
    )


def load_robot_config(path: str | Path) -> RobotConfig:
    """Carrega, valida e resolve o perfil ativo do arquivo informado."""
    source_path = Path(path).expanduser().resolve()
    if not source_path.is_file():
        raise ConfigError(f'arquivo de configuracao nao encontrado: {source_path}')
    try:
        raw = yaml.safe_load(source_path.read_text(encoding='utf-8'))
    except yaml.YAMLError as error:
        raise ConfigError(f'YAML invalido em {source_path}: {error}') from error
    root = _mapping(raw, 'raiz')
    unknown = set(root) - ROOT_KEYS
    if unknown:
        raise ConfigError(f'chaves desconhecidas na raiz: {", ".join(sorted(unknown))}')

    schema_version = _required(root, 'schema_version', 'raiz')
    if (
        isinstance(schema_version, bool)
        or not isinstance(schema_version, int)
        or schema_version != SUPPORTED_SCHEMA_VERSION
    ):
        raise ConfigError(
            f'schema_version={schema_version!r} nao suportado; '
            f'esperado {SUPPORTED_SCHEMA_VERSION}'
        )
    mode = _nonempty_string(_required(root, 'mode', 'raiz'), 'raiz.mode')
    if mode not in SUPPORTED_MODES:
        raise ConfigError(f'modo desconhecido {mode!r}; use mock, simulation ou real')
    active_robot = _nonempty_string(
        _required(root, 'active_robot', 'raiz'), 'raiz.active_robot'
    )
    robots = _mapping(_required(root, 'robots', 'raiz'), 'raiz.robots')
    if not robots:
        raise ConfigError('raiz.robots deve conter pelo menos um perfil')
    profiles: dict[str, RobotProfile] = {}
    for raw_name, raw_profile in robots.items():
        name = _nonempty_string(raw_name, 'raiz.robots.<nome>')
        profiles[name] = _validate_profile(
            name,
            raw_profile,
            f'raiz.robots.{name}',
        )
    external_contracts = {
        (profile.motion.command_topic, profile.motion.odom_topic)
        for profile in profiles.values()
    }
    if len(external_contracts) != 1:
        raise ConfigError(
            'todos os perfis devem compartilhar command_topic e odom_topic externos'
        )
    if active_robot not in profiles:
        available = ', '.join(sorted(profiles))
        raise ConfigError(
            f'robo ativo {active_robot!r} nao existe; disponiveis: {available}'
        )
    profile = profiles[active_robot]
    if mode == 'real':
        if not profile.readiness.real:
            details = '; '.join(profile.readiness.blockers)
            raise ConfigError(f'{active_robot} nao esta liberado para modo real: {details}')
        if profile.drive.calibration_status != 'validated':
            raise ConfigError(
                f'{active_robot} nao pode usar modo real com calibracao '
                f'{profile.drive.calibration_status!r}'
            )
        if profile.drive.hardware_plugin is None:
            raise ConfigError(
                f'{active_robot} nao possui hardware_plugin para o modo real'
            )
    return RobotConfig(
        schema_version=schema_version,
        active_robot=active_robot,
        mode=mode,
        profile=profile,
        source_path=source_path,
    )
