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


def test_hema_can_be_selected_in_mock(tmp_path, raw_config):
    raw = copy.deepcopy(raw_config)
    raw['active_robot'] = 'hema'
    config = load_robot_config(write_config(tmp_path, raw))
    assert config.profile.drive.backend == 'bicycle_analog'
    assert config.profile.drive.pulses_per_wheel_rev == 15
    assert config.profile.description.mock_xacro_mappings['backend'] == 'none'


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
