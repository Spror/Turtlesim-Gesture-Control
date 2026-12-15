"""Check which detection parameters the launch file passes on top of the YAML file."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest

LAUNCH_FILE = (
    Path(__file__).parent.parent / 'launch' / 'turtlesim_gesture_control.launch.py')


def overrides_for(arguments):
    """Return the overrides passed after the parameter file for the given launch arguments."""
    spec = importlib.util.spec_from_file_location('launch_file', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    context = LaunchContext()
    context.launch_configurations.update({'detection_params': 'custom.yaml', **arguments})
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.name in (
                'detector', 'camera_index', 'show_debug_windows'):
            entity.execute(context)

    params_file, *overrides = module.detection_parameters(context)
    assert params_file.perform(context) == 'custom.yaml'
    return {name: value.evaluate(context)
            for override in overrides for name, value in override.items()}


@pytest.mark.parametrize('arguments, expected', [
    # Regression: the launch defaults used to override the values from the YAML file
    ({}, {}),
    ({'detector': 'convexity_defects'}, {'detector': 'convexity_defects'}),
    ({'camera_index': '0'}, {'camera_index': 0}),
    ({'show_debug_windows': 'false'}, {'show_debug_windows': False}),
    ({'camera_index': '2', 'show_debug_windows': 'true'},
     {'camera_index': 2, 'show_debug_windows': True}),
])
def test_only_given_arguments_override_the_file(arguments, expected):
    assert overrides_for(arguments) == expected
