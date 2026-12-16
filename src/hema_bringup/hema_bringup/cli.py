"""Linha de comando para validar um robot_config.yaml sem iniciar ROS."""

import argparse
import json
from pathlib import Path

from .config import ConfigError, load_robot_config


def main() -> int:
    """Valida a configuracao e imprime um resumo em JSON."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('config', type=Path, help='caminho para robot_config.yaml')
    args = parser.parse_args()
    try:
        config = load_robot_config(args.config)
    except ConfigError as error:
        parser.error(str(error))
    profile = config.profile
    print(json.dumps({
        'schema_version': config.schema_version,
        'active_robot': config.active_robot,
        'mode': config.mode,
        'description_package': profile.description.package,
        'description_xacro': profile.description.xacro,
        'drive_backend': profile.drive.backend,
        'real_ready': profile.readiness.real,
        'config_path': str(config.source_path),
    }, indent=2, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
