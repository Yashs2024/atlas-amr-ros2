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
"""Unit tests for M8.2 strict waypoints YAML validation."""

from pathlib import Path

from amr_mission.mission_logic import (
    load_waypoints_yaml,
    validate_waypoints_dict,
    WaypointValidationError,
)
import pytest


def _valid_dict():
    return {
        'frame_id': 'map',
        'stations': [
            {'id': 'station_a', 'name': 'Bay A', 'x': 2.8, 'y': 0.0, 'yaw': 0.0},
            {'id': 'station_b', 'name': 'Bay B', 'x': 0.2, 'y': 2.3, 'yaw': 3.14},
            {'id': 'station_c', 'name': 'Bay C', 'x': -1.0, 'y': -2.3, 'yaw': 0.0},
        ],
    }


def test_load_installed_project_waypoints_yaml():
    cfg_path = Path(__file__).resolve().parent.parent / 'config' / 'waypoints.yaml'
    wm = load_waypoints_yaml(cfg_path)
    assert wm.frame_id == 'map'
    assert [s.station_id for s in wm.stations] == ['station_a', 'station_b', 'station_c']


def test_reject_wrong_or_missing_frame_id():
    d = _valid_dict()
    d['frame_id'] = 'odom'
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)

    del d['frame_id']
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)


def test_reject_empty_or_non_list_stations():
    d = _valid_dict()
    d['stations'] = []
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)

    d['stations'] = {'id': 'only_one'}
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)


def test_reject_missing_fields_and_duplicate_ids():
    d = _valid_dict()
    del d['stations'][1]['yaw']
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)

    d2 = _valid_dict()
    d2['stations'][2]['id'] = 'station_a'
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d2)


@pytest.mark.parametrize('bad_val', [float('nan'), float('inf'), float('-inf'), True, '1.0', None])
def test_reject_non_finite_and_invalid_numeric_types(bad_val):
    d = _valid_dict()
    d['stations'][0]['x'] = bad_val
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)


def test_reject_invalid_root_and_empty_strings():
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(['not', 'a', 'mapping'])

    d = _valid_dict()
    d['stations'][0]['name'] = '   '
    with pytest.raises(WaypointValidationError):
        validate_waypoints_dict(d)
