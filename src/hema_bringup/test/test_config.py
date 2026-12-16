"""Testes do contrato de configuracao comum dos robos."""

import copy
from pathlib import Path

import pytest
import yaml

from hema_bringup.config import ConfigError, load_robot_config


REPOSITORY_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CONFIG = REPOSITORY_ROOT / 'robot_config.yaml'


@pytest.fixture
def raw_config():
    return yaml.safe_load(DEFAULT_CONFIG.read_text(encoding='utf-8'))


def write_config(tmp_path, raw):
    path = tmp_path / 'robot_config.yaml'
    path.write_text(yaml.safe_dump(raw, sort_keys=False), encoding='utf-8')
    return path


def test_default_profile_is_safe_mock():
    config = load_robot_config(DEFAULT_CONFIG)
    assert config.active_robot == 'minihema'
    assert config.mode == 'mock'
    assert config.profile.description.mock_xacro_mappings['sim_mode'] is True
    assert config.profile.geometry.wheel_radius_m == pytest.approx(0.0332)
    assert config.profile.motion.command_topic == '/cmd_vel'
    assert config.profile.motion.odom_topic == '/odom'
    assert config.profile.motion.max_linear_m_s == pytest.approx(0.12)
    assert config.profile.drive.hardware_plugin == (
        'firmware_minihema/MinihemaHardware'
    )


def test_hema_can_be_selected_in_mock(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['active_robot'] = 'hema'
    config = load_robot_config(write_config(tmp_path, raw))
    assert config.profile.drive.backend == 'bicycle_analog'
    assert config.profile.drive.logic_package == 'hema_bicycle_backend'
    assert config.profile.drive.hardware_plugin is None
    assert config.profile.drive.pulses_per_wheel_rev == 15
    assert config.profile.description.mock_xacro_mappings['backend'] == 'none'
    assert config.profile.simulation.controllers[-1] == 'diff_controller'


def test_both_profiles_have_classic_simulation(tmp_path, raw_config):
    minihema = load_robot_config(DEFAULT_CONFIG)
    assert minihema.profile.simulation.backend == 'classic'
    assert minihema.profile.simulation.controllers[-1] == 'diff_controller'

    raw = copy.deepcopy(raw_config)
    raw['active_robot'] = 'hema'
    hema = load_robot_config(write_config(tmp_path, raw))
    assert hema.profile.simulation.backend == 'classic'
    assert hema.profile.simulation.xacro_mappings['normalize_frames'] is True
    assert hema.profile.simulation.controller_file == 'config/controllers_diff.yaml'
    assert hema.profile.motion.command_topic == minihema.profile.motion.command_topic
    assert hema.profile.motion.odom_topic == minihema.profile.motion.odom_topic


def test_hema_real_mode_is_blocked(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['active_robot'] = 'hema'
    raw['mode'] = 'real'
    with pytest.raises(ConfigError, match='nao esta liberado para modo real'):
        load_robot_config(write_config(tmp_path, raw))


def test_unknown_robot_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['active_robot'] = 'desconhecido'
    with pytest.raises(ConfigError, match='nao existe'):
        load_robot_config(write_config(tmp_path, raw))


def test_duplicate_gpio_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['hema']['drive']['gpio']['right_hall'] = 21
    with pytest.raises(ConfigError, match='GPIO BCM 21 repetido'):
        load_robot_config(write_config(tmp_path, raw))


def test_invalid_geometry_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['minihema']['geometry']['effective_wheel_radius_m'] = 0
    with pytest.raises(ConfigError, match='deve ser finito e positivo'):
        load_robot_config(write_config(tmp_path, raw))


def test_unknown_root_key_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['typo'] = True
    with pytest.raises(ConfigError, match='chaves desconhecidas na raiz'):
        load_robot_config(write_config(tmp_path, raw))


def test_absolute_simulation_world_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['minihema']['simulation']['world'] = '/tmp/world.world'
    with pytest.raises(ConfigError, match='deve ser relativo ao pacote'):
        load_robot_config(write_config(tmp_path, raw))


def test_relative_motion_topic_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['hema']['motion']['command_topic'] = 'cmd_vel'
    with pytest.raises(ConfigError, match='topico ROS absoluto'):
        load_robot_config(write_config(tmp_path, raw))


def test_profiles_must_share_external_topics(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['hema']['motion']['odom_topic'] = '/hema/odom'
    with pytest.raises(ConfigError, match='todos os perfis devem compartilhar'):
        load_robot_config(write_config(tmp_path, raw))


def test_slow_watchdog_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['minihema']['motion']['watchdog_rate_hz'] = 2
    with pytest.raises(ConfigError, match='ao menos duas vezes'):
        load_robot_config(write_config(tmp_path, raw))


def test_unknown_drive_key_is_rejected(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['robots']['hema']['drive']['throtle_typo'] = 0.5
    with pytest.raises(ConfigError, match='chaves desconhecidas'):
        load_robot_config(write_config(tmp_path, raw))
