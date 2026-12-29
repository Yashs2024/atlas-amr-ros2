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
"""
Pure Python mission logic for Atlas AMR (M8.2–M8.3).

Contains zero ROS imports so every validator, quaternion helper,
readiness check, FSM transition, timeout, retry, race-condition guard,
and CSV formatter is deterministically testable under pytest.
"""

import csv
from dataclasses import dataclass
from enum import Enum
import io
import math
from pathlib import Path
from typing import Any, List, Mapping, Optional, Tuple, Union

import yaml

REQUIRED_STATION_KEYS = ('id', 'name', 'x', 'y', 'yaw')

CSV_COLUMNS = (
    'run_id',
    'waypoint_id',
    'waypoint_name',
    'attempt',
    'goal_x',
    'goal_y',
    'goal_yaw',
    'start_sim_s',
    'end_sim_s',
    'start_wall_iso',
    'end_wall_iso',
    'sim_duration_s',
    'wall_duration_s',
    'result',
    'retry_count',
    'estimated_final_xy_error_m',
    'estimated_final_yaw_error_rad',
    'notes',
)


class WaypointValidationError(ValueError):
    """Raised when a waypoints YAML document fails strict schema validation."""


@dataclass(frozen=True)
class Station:
    """Validated inspection station pose in the map frame."""

    station_id: str
    name: str
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class MissionWaypoints:
    """Validated waypoint collection for a sequential mission."""

    frame_id: str
    stations: List[Station]


class MissionState(str, Enum):
    """Canonical external mission states published on /mission/status."""

    IDLE = 'IDLE'
    WAIT_FOR_SERVER = 'WAIT_FOR_SERVER'
    SEND_GOAL = 'SEND_GOAL'
    NAVIGATING = 'NAVIGATING'
    CANCELING = 'CANCELING'
    ARRIVED = 'ARRIVED'
    COMPLETED = 'COMPLETED'
    FAILED = 'FAILED'
    CANCELED = 'CANCELED'


class ActionResult(str, Enum):
    """Normalized terminal NavigateToPose outcomes."""

    SUCCEEDED = 'SUCCEEDED'
    ABORTED = 'ABORTED'
    CANCELED = 'CANCELED'
    REJECTED = 'REJECTED'


class CancelReason(str, Enum):
    """Origin of an active or latched cancellation request."""

    NONE = 'NONE'
    TIMEOUT = 'TIMEOUT'
    OPERATOR_STOP = 'OPERATOR_STOP'
    SAFETY_FAULT = 'SAFETY_FAULT'
    LOCALIZATION_FAULT = 'LOCALIZATION_FAULT'
    SERVER_DISCONNECTED = 'SERVER_DISCONNECTED'


@dataclass(frozen=True)
class MissionConfig:
    """Timing and retry policy parameters for MissionStateMachine."""

    server_timeout_s: float = 15.0
    goal_timeout_s: float = 120.0
    goal_wall_timeout_s: float = 240.0
    cancel_timeout_s: float = 10.0
    max_retries: int = 0
    error_goal_terminated_grace_s: float = 2.0


@dataclass(frozen=True)
class MissionCsvRow:
    """One serialized mission goal-attempt row."""

    run_id: str
    waypoint_id: str
    waypoint_name: str
    attempt: int
    goal_x: float
    goal_y: float
    goal_yaw: float
    start_sim_s: float
    end_sim_s: float
    start_wall_iso: str
    end_wall_iso: str
    sim_duration_s: float
    wall_duration_s: float
    result: str
    retry_count: int
    estimated_final_xy_error_m: Optional[float]
    estimated_final_yaw_error_rad: Optional[float]
    notes: str = ''


def _as_finite_float(value: Any, field_name: str, station_id: str) -> float:
    """Convert numeric (non-bool) value to a finite float or raise."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise WaypointValidationError(
            f"Station '{station_id}' field '{field_name}' must be a finite number, "
            f'got {type(value).__name__}'
        )
    result = float(value)
    if not math.isfinite(result):
        raise WaypointValidationError(
            f"Station '{station_id}' field '{field_name}' must be finite, got {value!r}"
        )
    return result


def validate_waypoints_dict(data: Any, expected_frame_id: str = 'map') -> MissionWaypoints:
    """Strictly validate a parsed waypoints YAML mapping."""
    if not isinstance(data, Mapping):
        raise WaypointValidationError('Waypoints root document must be a mapping')

    if 'frame_id' not in data:
        raise WaypointValidationError("Missing required top-level key 'frame_id'")
    frame_id = data['frame_id']
    if not isinstance(frame_id, str) or not frame_id.strip():
        raise WaypointValidationError("Top-level 'frame_id' must be a non-empty string")
    if frame_id != expected_frame_id:
        raise WaypointValidationError(
            f"Invalid frame_id '{frame_id}'; expected '{expected_frame_id}'"
        )

    if 'stations' not in data:
        raise WaypointValidationError("Missing required top-level key 'stations'")
    raw_stations = data['stations']
    if not isinstance(raw_stations, list) or len(raw_stations) == 0:
        raise WaypointValidationError("Top-level 'stations' must be a non-empty list")

    seen_ids = set()
    stations: List[Station] = []
    for idx, entry in enumerate(raw_stations):
        if not isinstance(entry, Mapping):
            raise WaypointValidationError(f'Station entry at index {idx} must be a mapping')

        missing = [k for k in REQUIRED_STATION_KEYS if k not in entry]
        if missing:
            raise WaypointValidationError(
                f"Station entry at index {idx} missing required keys: {', '.join(missing)}"
            )

        station_id = entry['id']
        if not isinstance(station_id, str) or not station_id.strip():
            raise WaypointValidationError(
                f"Station entry at index {idx} field 'id' must be a non-empty string"
            )
        if station_id in seen_ids:
            raise WaypointValidationError(f"Duplicate station id '{station_id}'")
        seen_ids.add(station_id)

        station_name = entry['name']
        if not isinstance(station_name, str) or not station_name.strip():
            raise WaypointValidationError(
                f"Station '{station_id}' field 'name' must be a non-empty string"
            )

        x = _as_finite_float(entry['x'], 'x', station_id)
        y = _as_finite_float(entry['y'], 'y', station_id)
        yaw = _as_finite_float(entry['yaw'], 'yaw', station_id)

        stations.append(Station(station_id=station_id, name=station_name, x=x, y=y, yaw=yaw))

    return MissionWaypoints(frame_id=frame_id, stations=stations)


def load_waypoints_yaml(
    yaml_path: Union[str, Path],
    expected_frame_id: str = 'map',
) -> MissionWaypoints:
    """Load and strictly validate a waypoints YAML file."""
    path = Path(yaml_path)
    if not path.is_file():
        raise WaypointValidationError(f'Waypoints file not found: {path}')
    try:
        raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise WaypointValidationError(f'Invalid YAML syntax in {path}: {exc}') from exc
    return validate_waypoints_dict(raw, expected_frame_id=expected_frame_id)


def wrap_angle(yaw_rad: float) -> float:
    """Wrap finite yaw angle to (-pi, pi]."""
    if isinstance(yaw_rad, bool) or not isinstance(yaw_rad, (int, float)):
        raise ValueError(f'Yaw must be a finite number, got {type(yaw_rad).__name__}')
    yaw = float(yaw_rad)
    if not math.isfinite(yaw):
        raise ValueError(f'Yaw must be finite, got {yaw_rad!r}')
    wrapped = (yaw + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped


def yaw_to_quaternion(yaw_rad: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw angle (rad) to normalized quaternion (x, y, z, w)."""
    half = 0.5 * wrap_angle(yaw_rad)
    z = math.sin(half)
    w = math.cos(half)
    norm = math.hypot(z, w)
    return (0.0, 0.0, z / norm, w / norm)


def quaternion_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Convert quaternion (x, y, z, w) to wrapped planar yaw (rad)."""
    vals = (qx, qy, qz, qw)
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in vals):
        raise ValueError('Quaternion components must be finite numbers')
    if any(not math.isfinite(float(v)) for v in vals):
        raise ValueError('Quaternion components must be finite')
    norm = math.sqrt(sum(float(v) * float(v) for v in vals))
    if norm < 1e-12:
        raise ValueError('Quaternion has zero norm')
    x, y, z, w = (float(v) / norm for v in vals)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return wrap_angle(math.atan2(siny_cosp, cosy_cosp))


def compute_estimated_pose_error(
    actual_x: float,
    actual_y: float,
    actual_yaw: float,
    goal_x: float,
    goal_y: float,
    goal_yaw: float,
) -> Tuple[float, float]:
    """Compute estimated (xy_error_m, abs_yaw_error_rad) from AMCL TF."""
    xy_err = math.hypot(actual_x - goal_x, actual_y - goal_y)
    yaw_err = abs(wrap_angle(actual_yaw - goal_yaw))
    return (xy_err, yaw_err)


def evaluate_guard_health(
    state_str: str,
    diag_level: int,
    age_s: float,
    max_age_s: float,
    require_idle_or_normal: bool = False,
) -> Tuple[bool, str]:
    """
    Validate velocity_guard diagnostics health.

    Accepts healthy IDLE_CMD_TIMEOUT and NORMAL (level OK=0) before mission
    start so the mission can begin cleanly when idle.
    """
    if not math.isfinite(age_s) or age_s < 0.0 or age_s > max_age_s:
        return (False, 'GUARD_DIAG_STALE')
    if diag_level >= 2 or state_str in ('FAULT', 'ESTOP_LATCHED'):
        return (False, f'GUARD_{state_str or "ERROR"}')
    if require_idle_or_normal:
        if state_str not in ('NORMAL', 'IDLE_CMD_TIMEOUT') or diag_level != 0:
            return (False, f'GUARD_NOT_READY_{state_str or "UNKNOWN"}')
    return (True, 'OK')


def evaluate_localization_health(
    has_pose: bool,
    pose_age_s: float,
    max_pose_age_s: float,
    sigma_xy_m: float,
    max_sigma_xy_m: float,
    sigma_yaw_rad: float,
    max_sigma_yaw_rad: float,
    tf_ok: bool,
    tf_age_s: float,
    max_tf_age_s: float,
) -> Tuple[bool, str]:
    """Check /amcl_pose freshness, covariance bounds, and TF validity continuously."""
    if not tf_ok:
        return (False, 'TF_UNAVAILABLE')
    if not math.isfinite(tf_age_s) or tf_age_s < 0.0 or tf_age_s > max_tf_age_s:
        return (False, 'TF_STALE')
    if not has_pose:
        return (False, 'AMCL_POSE_MISSING')
    if not math.isfinite(pose_age_s) or pose_age_s < 0.0 or pose_age_s > max_pose_age_s:
        return (False, 'AMCL_POSE_STALE')
    if not math.isfinite(sigma_xy_m) or sigma_xy_m < 0.0 or sigma_xy_m > max_sigma_xy_m:
        return (False, 'AMCL_SIGMA_XY_HIGH')
    if (not math.isfinite(sigma_yaw_rad) or sigma_yaw_rad < 0.0 or
            sigma_yaw_rad > max_sigma_yaw_rad):
        return (False, 'AMCL_SIGMA_YAW_HIGH')
    return (True, 'OK')


class MissionStateMachine:
    """
    ROS-independent sequential waypoint mission state machine.

    Enforces:
      - At most one active goal attempt at any instant (monotonic attempt_id).
      - Dual-clock goal deadlines (sim + steady wall).
      - Bounded retries ONLY on confirmed ABORTED or timeout-induced CANCELED.
      - Late SUCCEEDED after operator stop or safety fault never dispatches
        another waypoint.
      - Pending-acceptance cancellation keeps FSM in CANCELING until resolved.
    """

    def __init__(self, stations: List[Station], config: Optional[MissionConfig] = None):
        """Initialize the mission FSM with validated stations and config."""
        if not stations:
            raise ValueError('stations must be non-empty')
        cfg = config or MissionConfig()
        if cfg.max_retries < 0 or cfg.max_retries > 1:
            raise ValueError('max_retries must be in [0, 1]')
        if (cfg.server_timeout_s <= 0.0 or cfg.goal_timeout_s <= 0.0 or
                cfg.goal_wall_timeout_s <= 0.0 or cfg.cancel_timeout_s <= 0.0):
            raise ValueError('All timeouts must be positive')

        self._stations = list(stations)
        self._cfg = cfg
        self._state = MissionState.IDLE
        self._reason = 'INITIALIZED'
        self._waypoint_index = 0
        self._active_attempt_id = 0
        self._waypoint_attempt_num = 0
        self._retries_used = 0

        self._wait_start_wall_s = 0.0
        self._goal_start_sim_s = 0.0
        self._goal_start_wall_s = 0.0
        self._cancel_start_wall_s = 0.0
        self._cancel_reason = CancelReason.NONE
        self._stop_latched = False
        self._cancel_pending_acceptance = False
        self._error_terminated_grace_end_wall_s: Optional[float] = None

    @property
    def state(self) -> MissionState:
        """Return current mission state."""
        return self._state

    @property
    def reason(self) -> str:
        """Return human-readable reason for current state."""
        return self._reason

    @property
    def waypoint_index(self) -> int:
        """Return zero-based index of current waypoint."""
        return self._waypoint_index

    @property
    def total_waypoints(self) -> int:
        """Return total number of waypoints in mission."""
        return len(self._stations)

    @property
    def current_station(self) -> Optional[Station]:
        """Return current station or None when all waypoints are complete."""
        if 0 <= self._waypoint_index < len(self._stations):
            return self._stations[self._waypoint_index]
        return None

    @property
    def active_attempt_id(self) -> int:
        """Return current monotonic attempt ID."""
        return self._active_attempt_id

    @property
    def waypoint_attempt_num(self) -> int:
        """Return 1-based attempt number for the current waypoint."""
        return self._waypoint_attempt_num

    @property
    def retries_used(self) -> int:
        """Return retries consumed on the current waypoint."""
        return self._retries_used

    @property
    def is_terminal(self) -> bool:
        """Return True if mission reached COMPLETED, FAILED, or CANCELED."""
        return self._state in (
            MissionState.COMPLETED,
            MissionState.FAILED,
            MissionState.CANCELED,
        )

    def start(self, now_wall_s: float) -> None:
        """Transition from IDLE to WAIT_FOR_SERVER."""
        if self._state != MissionState.IDLE:
            raise RuntimeError(f'Cannot start mission from state {self._state}')
        self._wait_start_wall_s = now_wall_s
        self._state = MissionState.WAIT_FOR_SERVER
        self._reason = 'WAITING_FOR_READINESS'

    def on_readiness_tick(
        self,
        now_wall_s: float,
        all_ready: bool,
        missing_detail: str = '',
    ) -> MissionState:
        """Advance WAIT_FOR_SERVER based on live readiness polling."""
        if self._state != MissionState.WAIT_FOR_SERVER:
            return self._state
        if self._stop_latched:
            self._state = (
                MissionState.CANCELED
                if self._cancel_reason == CancelReason.OPERATOR_STOP
                else MissionState.FAILED
            )
            self._reason = self._cancel_reason.value
            return self._state
        if all_ready:
            self._state = MissionState.SEND_GOAL
            self._reason = 'READY_TO_SEND_GOAL'
            return self._state
        if (now_wall_s - self._wait_start_wall_s) >= self._cfg.server_timeout_s:
            self._state = MissionState.FAILED
            self._reason = f'READINESS_TIMEOUT:{missing_detail or "UNKNOWN"}'
        return self._state

    def begin_send_goal(self, now_sim_s: float, now_wall_s: float) -> int:
        """Allocate a new attempt_id when dispatching the current waypoint."""
        if self._state != MissionState.SEND_GOAL:
            raise RuntimeError(f'Cannot send goal from state {self._state}')
        if self._stop_latched:
            raise RuntimeError('Cannot dispatch goal after stop/fault latch')
        self._active_attempt_id += 1
        self._waypoint_attempt_num += 1
        self._goal_start_sim_s = now_sim_s
        self._goal_start_wall_s = now_wall_s
        self._cancel_reason = CancelReason.NONE
        self._cancel_pending_acceptance = False
        self._error_terminated_grace_end_wall_s = None
        self._reason = 'GOAL_DISPATCHED'
        return self._active_attempt_id

    def on_goal_response(
        self,
        attempt_id: int,
        accepted: bool,
        now_wall_s: float,
    ) -> Tuple[MissionState, bool]:
        """
        Handle NavigateToPose goal acceptance/rejection.

        Returns (new_state, should_cancel_handle).
        """
        if attempt_id != self._active_attempt_id:
            # Stale late acceptance must defensively cancel the orphan handle.
            return (self._state, accepted)

        if self._state == MissionState.CANCELING and self._cancel_pending_acceptance:
            self._cancel_pending_acceptance = False
            if accepted:
                self._cancel_start_wall_s = now_wall_s
                self._reason = f'CANCELING_LATE_ACCEPTED:{self._cancel_reason.value}'
                return (self._state, True)
            self._finalize_stop_without_retry('GOAL_REJECTED_DURING_CANCEL')
            return (self._state, False)

        if self._state != MissionState.SEND_GOAL:
            return (self._state, accepted)

        if not accepted:
            self._state = MissionState.FAILED
            self._reason = 'GOAL_REJECTED'
            return (self._state, False)

        if self._stop_latched:
            self._state = MissionState.CANCELING
            self._cancel_start_wall_s = now_wall_s
            self._reason = f'CANCELING_AFTER_STOP:{self._cancel_reason.value}'
            return (self._state, True)

        self._state = MissionState.NAVIGATING
        self._reason = 'GOAL_ACCEPTED'
        return (self._state, False)

    def request_cancel(self, reason: CancelReason, now_wall_s: float) -> bool:
        """
        Request cancellation due to timeout, operator stop, or fault.

        Returns True if caller should invoke cancel_goal_async on an active handle.
        """
        if self.is_terminal:
            return False

        if reason != CancelReason.TIMEOUT:
            self._stop_latched = True

        # Preserve a non-timeout stop/fault reason if one already happened.
        if self._cancel_reason in (CancelReason.NONE, CancelReason.TIMEOUT):
            self._cancel_reason = reason

        if self._state == MissionState.WAIT_FOR_SERVER:
            self._finalize_stop_without_retry(reason.value)
            return False

        if self._state == MissionState.SEND_GOAL:
            self._state = MissionState.CANCELING
            self._cancel_pending_acceptance = True
            self._cancel_start_wall_s = now_wall_s
            self._reason = f'CANCEL_PENDING_ACCEPTANCE:{reason.value}'
            return False

        if self._state == MissionState.NAVIGATING:
            self._state = MissionState.CANCELING
            self._cancel_start_wall_s = now_wall_s
            self._reason = f'CANCELING:{reason.value}'
            return True

        return False

    def on_cancel_response(self, attempt_id: int, error_goal_terminated: bool, now_wall_s: float):
        """Record cancel service response for ERROR_GOAL_TERMINATED grace handling."""
        if attempt_id != self._active_attempt_id or self._state != MissionState.CANCELING:
            return
        if error_goal_terminated:
            self._error_terminated_grace_end_wall_s = (
                now_wall_s + self._cfg.error_goal_terminated_grace_s
            )
            self._reason = 'CANCEL_WAITING_TERMINAL_RESULT'

    def on_timer_tick(self, now_sim_s: float, now_wall_s: float) -> Tuple[MissionState, bool]:
        """
        Evaluate dual-clock goal timeouts and cancel confirmation deadlines.

        Returns (new_state, should_send_cancel).
        """
        if self._state == MissionState.NAVIGATING:
            sim_elapsed = now_sim_s - self._goal_start_sim_s
            wall_elapsed = now_wall_s - self._goal_start_wall_s
            if sim_elapsed >= self._cfg.goal_timeout_s:
                return (
                    self._state_after_cancel_req(CancelReason.TIMEOUT, now_wall_s),
                    True,
                )
            if wall_elapsed >= self._cfg.goal_wall_timeout_s:
                return (
                    self._state_after_cancel_req(CancelReason.TIMEOUT, now_wall_s),
                    True,
                )
        elif self._state == MissionState.CANCELING:
            if (self._error_terminated_grace_end_wall_s is not None and
                    now_wall_s >= self._error_terminated_grace_end_wall_s):
                self._state = MissionState.FAILED
                self._reason = 'UNCONFIRMED_CANCEL'
                return (self._state, False)
            if (now_wall_s - self._cancel_start_wall_s) >= self._cfg.cancel_timeout_s:
                self._state = MissionState.FAILED
                self._reason = 'CANCEL_UNCONFIRMED_TIMEOUT'
                return (self._state, False)
        return (self._state, False)

    def _state_after_cancel_req(self, reason: CancelReason, now_wall_s: float) -> MissionState:
        self.request_cancel(reason, now_wall_s)
        return self._state

    def on_goal_result(self, attempt_id: int, result: ActionResult) -> MissionState:
        """
        Handle terminal action result for attempt_id.

        Stale attempt IDs are discarded. A late SUCCEEDED result arriving after
        an operator stop or safety/localization/disconnect fault NEVER dispatches
        another waypoint.
        """
        if attempt_id != self._active_attempt_id or self.is_terminal:
            return self._state
        if self._state not in (MissionState.NAVIGATING, MissionState.CANCELING):
            return self._state

        # Critical race-condition invariant (ChatGPT review correction #3)
        if self._stop_latched:
            suffix = 'LATE_SUCCEEDED' if result == ActionResult.SUCCEEDED else result.value
            self._finalize_stop_without_retry(f'{self._cancel_reason.value}:{suffix}')
            return self._state

        if result == ActionResult.SUCCEEDED:
            self._state = MissionState.ARRIVED
            self._reason = 'GOAL_SUCCEEDED'
            return self._state

        if result == ActionResult.REJECTED:
            self._state = MissionState.FAILED
            self._reason = 'GOAL_REJECTED'
            return self._state

        if result == ActionResult.ABORTED:
            if self._retries_used < self._cfg.max_retries:
                self._retries_used += 1
                self._state = MissionState.SEND_GOAL
                self._reason = 'RETRY_AFTER_ABORT'
            else:
                self._state = MissionState.FAILED
                self._reason = 'GOAL_ABORTED'
            return self._state

        # result == ActionResult.CANCELED
        if self._cancel_reason == CancelReason.TIMEOUT:
            if self._retries_used < self._cfg.max_retries:
                self._retries_used += 1
                self._cancel_reason = CancelReason.NONE
                self._state = MissionState.SEND_GOAL
                self._reason = 'RETRY_AFTER_TIMEOUT_CANCEL'
            else:
                self._state = MissionState.FAILED
                self._reason = 'GOAL_TIMEOUT_CANCELED'
            return self._state

        self._state = MissionState.CANCELED
        self._reason = 'GOAL_CANCELED'
        return self._state

    def advance_after_arrival(self) -> MissionState:
        """Advance from ARRIVED to next waypoint SEND_GOAL or COMPLETED."""
        if self._state != MissionState.ARRIVED:
            raise RuntimeError(f'Cannot advance from state {self._state}')
        if self._stop_latched:
            self._finalize_stop_without_retry(f'{self._cancel_reason.value}:POST_ARRIVAL_STOP')
            return self._state

        self._waypoint_index += 1
        self._waypoint_attempt_num = 0
        self._retries_used = 0
        self._cancel_reason = CancelReason.NONE
        if self._waypoint_index >= len(self._stations):
            self._state = MissionState.COMPLETED
            self._reason = 'ALL_WAYPOINTS_REACHED'
        else:
            self._state = MissionState.SEND_GOAL
            self._reason = 'NEXT_WAYPOINT'
        return self._state

    def _finalize_stop_without_retry(self, detail: str) -> None:
        if self._cancel_reason == CancelReason.OPERATOR_STOP:
            self._state = MissionState.CANCELED
        else:
            self._state = MissionState.FAILED
        self._reason = detail


def csv_header() -> str:
    """Return CSV header line matching GEMINI_M8_DESIGN.md §3.4."""
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator='')
    writer.writerow(CSV_COLUMNS)
    return buf.getvalue()


def _fmt_opt_float(val: Optional[float]) -> str:
    if val is None:
        return ''
    if not math.isfinite(val):
        raise ValueError(f'CSV numeric field must be finite, got {val!r}')
    return f'{val:.5f}'


def format_csv_row(row: MissionCsvRow) -> str:
    """Format one MissionCsvRow without NaN/None corruption."""
    for name, val in (
        ('goal_x', row.goal_x),
        ('goal_y', row.goal_y),
        ('goal_yaw', row.goal_yaw),
        ('start_sim_s', row.start_sim_s),
        ('end_sim_s', row.end_sim_s),
        ('sim_duration_s', row.sim_duration_s),
        ('wall_duration_s', row.wall_duration_s),
    ):
        if not math.isfinite(val):
            raise ValueError(f'CSV field {name} must be finite, got {val!r}')

    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator='')
    writer.writerow([
        row.run_id,
        row.waypoint_id,
        row.waypoint_name,
        row.attempt,
        f'{row.goal_x:.4f}',
        f'{row.goal_y:.4f}',
        f'{row.goal_yaw:.4f}',
        f'{row.start_sim_s:.3f}',
        f'{row.end_sim_s:.3f}',
        row.start_wall_iso,
        row.end_wall_iso,
        f'{row.sim_duration_s:.3f}',
        f'{row.wall_duration_s:.3f}',
        row.result,
        row.retry_count,
        _fmt_opt_float(row.estimated_final_xy_error_m),
        _fmt_opt_float(row.estimated_final_yaw_error_rad),
        row.notes,
    ])
    return buf.getvalue()
