"""Load config/fsm_safmc.yaml."""
from pathlib import Path

import yaml

DEFAULT_PATH = Path(__file__).resolve().parents[2] / 'config' / 'fsm_safmc.yaml'


def load_config(path=DEFAULT_PATH):
    with open(path) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']
