"""D2 keyboard control from a single SSH/tmux terminal."""
import importlib.util
from pathlib import Path


def generate_launch_description():
    spec = importlib.util.spec_from_file_location('d2_launch_common', Path(__file__).with_name('d2_launch_common.py'))
    common = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(common)
    return common.description(default_keyboard=True)
