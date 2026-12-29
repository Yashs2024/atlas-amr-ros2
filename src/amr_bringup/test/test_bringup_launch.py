# Copyright 2026 Yash Surve
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Unit tests verifying amr_bringup mode routing, arguments, and invariants."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
import pytest

LAUNCH_FILE = Path(__file__).resolve().parent.parent / 'launch' / 'bringup.launch.py'


def _load_bringup_module():
    spec = importlib.util.spec_from_file_location('bringup_launch', LAUNCH_FILE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _eval_mode(mod, **kwargs):
    defaults = {
        'mode': 'navigation',
        'gui': 'false',
        'rviz': 'false',
        'world': 'warehouse',
        'map': '/tmp/map.yaml',
        'slam_params_file': '/tmp/slam.yaml',
        'amcl_params_file': '/tmp/amcl.yaml',
        'nav2_params_file': '/tmp/nav2.yaml',
        'guard_params_file': '/tmp/guard.yaml',
        'autostart': 'true',
        'use_composition': 'False',
        'log_level': 'info',
        'waypoints_file': '/tmp/waypoints.yaml',
        'start_mission': 'false',
    }
    defaults.update(kwargs)
    ctx = LaunchContext()
    ctx.launch_configurations.update(defaults)
    actions = mod._build_mode_actions(ctx)
    return ctx, actions


def _render(ctx, val):
    if isinstance(val, str):
        return val
    if hasattr(val, 'perform'):
        return val.perform(ctx)
    if isinstance(val, (list, tuple)):
        return ''.join(_render(ctx, sub) for sub in val)
    return str(val)


def _include_paths(ctx, actions):
    paths = []
    for a in actions:
        if isinstance(a, IncludeLaunchDescription):
            loc = getattr(
                a.launch_description_source,
                '_LaunchDescriptionSource__location',
                a.launch_description_source.location,
            )
            paths.append(_render(ctx, loc))
    return paths


def _include_args(ctx, actions):
    mapping = {}
    for a in actions:
        if isinstance(a, IncludeLaunchDescription):
            loc = getattr(
                a.launch_description_source,
                '_LaunchDescriptionSource__location',
                a.launch_description_source.location,
            )
            rendered = _render(ctx, loc)
            args = {}
            for k, v in a.launch_arguments:
                args[_render(ctx, k)] = _render(ctx, v)
            mapping[rendered] = args
    return mapping


def _node_names(ctx, actions):
    names = []
    for a in actions:
        if isinstance(a, Node):
            names.append(a.node_name if isinstance(a.node_name, str) else '')
    return names


def test_declared_arguments_and_headless_defaults():
    mod = _load_bringup_module()
    ld = mod.generate_launch_description()
    decls = {e.name: e for e in ld.entities if isinstance(e, DeclareLaunchArgument)}
    required = {'mode', 'gui', 'rviz', 'world', 'map', 'start_mission', 'waypoints_file'}
    assert required.issubset(decls.keys())
    assert set(decls['mode'].choices) == {'description', 'mapping', 'navigation', 'mission'}
    assert ''.join(s.text for s in decls['gui'].default_value) == 'false'
    assert ''.join(s.text for s in decls['rviz'].default_value) == 'false'
    assert ''.join(s.text for s in decls['start_mission'].default_value) == 'false'


def test_description_mode_isolated():
    mod = _load_bringup_module()
    ctx, actions = _eval_mode(mod, mode='description', gui='true', rviz='true')
    paths = _include_paths(ctx, actions)
    assert len(paths) == 1 and paths[0].endswith('amr_description/launch/display.launch.py')
    inc_args = _include_args(ctx, actions)[paths[0]]
    assert inc_args['gui'] == 'true'
    assert inc_args['rviz'] == 'true'
    assert _node_names(ctx, actions) == []


def test_mapping_mode_has_guard_and_slam_no_amcl_or_nav2():
    mod = _load_bringup_module()
    ctx, actions = _eval_mode(mod, mode='mapping', rviz='false')
    paths = _include_paths(ctx, actions)
    assert any(p.endswith('amr_simulation/launch/simulation.launch.py') for p in paths)
    assert any(p.endswith('amr_safety/launch/safety.launch.py') for p in paths)
    assert any(p.endswith('amr_navigation/launch/mapping.launch.py') for p in paths)
    assert not any('localization.launch.py' in p for p in paths)
    assert not any('navigation.launch.py' in p for p in paths)
    assert _node_names(ctx, actions) == []
    args_map = _include_args(ctx, actions)
    sim_path = [p for p in paths if p.endswith('simulation.launch.py')][0]
    safety_path = [p for p in paths if p.endswith('safety.launch.py')][0]
    assert args_map[sim_path]['rviz'] == 'false'
    assert args_map[safety_path]['params_file'] == '/tmp/guard.yaml'

    ctx_r, actions_r = _eval_mode(mod, mode='mapping', rviz='true')
    rviz_nodes = [a for a in actions_r if isinstance(a, Node)]
    assert len(rviz_nodes) == 1 and rviz_nodes[0].node_executable == 'rviz2'
    paths_r = _include_paths(ctx_r, actions_r)
    sim_path_r = [p for p in paths_r if p.endswith('simulation.launch.py')][0]
    assert _include_args(ctx_r, actions_r)[sim_path_r]['rviz'] == 'false'


def test_navigation_mode_uses_single_guard_and_guarded_routing():
    mod = _load_bringup_module()
    ctx, actions = _eval_mode(mod, mode='navigation', rviz='true')
    paths = _include_paths(ctx, actions)
    assert any(p.endswith('amr_simulation/launch/simulation.launch.py') for p in paths)
    assert any(p.endswith('amr_navigation/launch/localization.launch.py') for p in paths)
    assert any(p.endswith('amr_navigation/launch/navigation.launch.py') for p in paths)
    # Must NOT include mapping or a duplicate standalone safety.launch.py
    assert not any('mapping.launch.py' in p for p in paths)
    assert not any('safety.launch.py' in p for p in paths)

    args_map = _include_args(ctx, actions)
    nav_path = [p for p in paths if p.endswith('navigation.launch.py')][0]
    assert args_map[nav_path]['cmd_vel_topic'] == '/cmd_vel_requested'
    assert args_map[nav_path]['launch_guard'] == 'true'
    assert args_map[nav_path]['guard_params_file'] == '/tmp/guard.yaml'
    assert args_map[nav_path]['use_sim_time'] == 'true'
    assert len([a for a in actions if isinstance(a, Node)]) == 1  # only rviz2


def test_mission_mode_explicit_start_gate():
    mod = _load_bringup_module()
    ctx_off, actions_off = _eval_mode(mod, mode='mission', start_mission='false')
    nodes_off = [a for a in actions_off if isinstance(a, Node)]
    assert nodes_off == []  # never auto-dispatches mission

    ctx_on, actions_on = _eval_mode(
        mod, mode='mission', start_mission='true', waypoints_file='/tmp/wp.yaml'
    )
    nodes_on = [a for a in actions_on if isinstance(a, Node)]
    assert len(nodes_on) == 1
    assert nodes_on[0].node_executable == 'mission_manager'
    paths_on = _include_paths(ctx_on, actions_on)
    assert not any('safety.launch.py' in p for p in paths_on)
    assert not any('mapping.launch.py' in p for p in paths_on)
    nav_path_on = [p for p in paths_on if p.endswith('navigation.launch.py')][0]
    assert _include_args(ctx_on, actions_on)[nav_path_on]['guard_params_file'] == '/tmp/guard.yaml'


@pytest.mark.parametrize('bad_mode', ['bogus', '', 'slam', 'nav'])
def test_invalid_mode_rejected(bad_mode):
    mod = _load_bringup_module()
    with pytest.raises(ValueError, match='Invalid mode'):
        _eval_mode(mod, mode=bad_mode)


@pytest.mark.parametrize('mode', ['description', 'mapping', 'navigation'])
def test_start_mission_rejected_outside_mission_mode(mode):
    mod = _load_bringup_module()
    with pytest.raises(ValueError, match='start_mission'):
        _eval_mode(mod, mode=mode, start_mission='true')
