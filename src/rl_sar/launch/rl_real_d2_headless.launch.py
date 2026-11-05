"""D2 joystick control, using the in-process Linux joydev reader."""
import importlib.util
from pathlib import Path


def generate_launch_description():
    spec = importlib.util.spec_from_file_location('d2_launch_common', Path(__file__).with_name('d2_launch_common.py'))
    common = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(common)
    return common.description(default_keyboard=False)
