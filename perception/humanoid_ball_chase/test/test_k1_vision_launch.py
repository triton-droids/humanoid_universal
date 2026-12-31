"""The K1 vision include must not switch off the gaze tracker that ball_chase.launch.py starts."""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'ball_chase.launch.py'


def test_k1_vision_include_keeps_gaze_tracking(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location('ball_chase_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    (tmp_path / 'launch').mkdir()
    (tmp_path / 'launch' / 'k1_vision.launch.py').write_text(
        'from launch import LaunchDescription\n'
        'from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration\n'
        'from launch.substitutions import LaunchConfiguration\n'
        'def generate_launch_description():\n'
        "    return LaunchDescription([DeclareLaunchArgument('enable_gaze_tracking'),\n"
        "        SetLaunchConfiguration('seen', LaunchConfiguration('enable_gaze_tracking'))])\n")
    monkeypatch.setattr(module, 'get_package_share_directory', lambda name: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(
        platform='booster_k1', vision_package='booster_k1_vision', vision_params_file='',
        enable_gaze_tracking='auto')
    inside = []

    def visit(entity):
        for child in entity.visit(context) or []:
            visit(child)
            inside.append(context.launch_configurations.get('seen'))

    for action in module._build_vision_actions(context, []):
        visit(action)
    assert 'false' in inside  # the include ran, with its own value
    assert context.launch_configurations['enable_gaze_tracking'] == 'auto'
