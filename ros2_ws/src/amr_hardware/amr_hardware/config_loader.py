"""SSOT YAML configuration loader for amr_hardware nodes."""

import os
from typing import Any, Dict, Optional

import yaml


def resolve_config_dir(explicit_dir: Optional[str] = None) -> str:
    """Resolve the repository config/ directory (SSOT).

    If explicit_dir is provided and non-empty, use it directly.
    Otherwise, walk upward from this file looking for config/sensor_params.yaml.
    """
    if explicit_dir:
        resolved = os.path.abspath(explicit_dir)
        if not os.path.isdir(resolved):
            raise FileNotFoundError(f"Configured config_dir does not exist: '{resolved}'")
        return resolved

    current = os.path.dirname(os.path.realpath(__file__))
    for _ in range(8):
        candidate = os.path.join(current, 'config')
        if os.path.isfile(os.path.join(candidate, 'sensor_params.yaml')):
            return candidate
        parent = os.path.dirname(current)
        if parent == current:
            break
        current = parent

    raise FileNotFoundError(
        "Could not locate SSOT config/ directory containing sensor_params.yaml. "
        "Pass -p config_dir:=/abs/path/to/repo/config"
    )


def load_yaml_file(config_dir: str, filename: str) -> Dict[str, Any]:
    """Load a YAML file from config_dir and validate it is a mapping."""
    path = os.path.join(config_dir, filename)
    if not os.path.isfile(path):
        raise FileNotFoundError(f"Missing SSOT config file: '{path}'")
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError(f"Expected mapping at root of '{path}'")
    return data


def load_sensor_params(config_dir: Optional[str] = None) -> Dict[str, Any]:
    """Load the top-level 'sensors' mapping from config/sensor_params.yaml."""
    cfg_dir = resolve_config_dir(config_dir)
    data = load_yaml_file(cfg_dir, 'sensor_params.yaml')
    return require_key(data, 'sensors', 'sensor_params.yaml')


def load_robot_params(config_dir: Optional[str] = None) -> Dict[str, Any]:
    """Load the top-level 'amr' mapping from config/robot_params.yaml."""
    cfg_dir = resolve_config_dir(config_dir)
    data = load_yaml_file(cfg_dir, 'robot_params.yaml')
    return require_key(data, 'amr', 'robot_params.yaml')


def require_key(mapping: Dict[str, Any], key: str, context: str) -> Any:
    """Return mapping[key] or raise a clear KeyError (no silent hardcoded defaults)."""
    if not isinstance(mapping, dict) or key not in mapping or mapping[key] is None:
        raise KeyError(f"Missing required SSOT config key '{key}' in {context}")
    return mapping[key]
