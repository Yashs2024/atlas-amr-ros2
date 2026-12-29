# Atlas AMR — M8 Waypoint Mission Manager Design

**Target artifact:** `ai_reviews/GEMINI_M8_DESIGN.md`

**Scope:** Milestone M8 (`M8.1`–`M8.6`, `M8.G`) only — `amr_mission` (`ament_python`) sequential waypoint mission manager using ROS 2 Jazzy `rclpy` and Nav2's `NavigateToPose` action server.

**Preserved baseline:** M0–M7 remain unchanged (`amr_description`, `amr_simulation`, `amr_navigation`, and `amr_safety` C++ `velocity_guard` as sole final `/cmd_vel` publisher); no edits to robot physics, `warehouse.pgm`/`.yaml`, `amcl.yaml`, `nav2.yaml`, or `velocity_guard`.

**Exclusions:** Design only — no production Python code, no custom path planner/controller, no M9 `amr_bringup` implementation, and no hardcoded guessed station coordinates.

---

## 1. Architecture, Interfaces & Safety Invariants

`mission_manager` operates strictly as a high-level supervisory action client above Nav2. It never publishes to `/cmd_vel` or `/cmd_vel_requested`, never duplicates motion control, and never bypasses `velocity_guard`.

```
[waypoints.yaml] ──► mission_manager (amr_mission, rclpy)
                         │  ▲  ▲  ▲
     /navigate_to_pose   │  │  │  └── /diagnostics (velocity_guard health)
     (NavigateToPose)    │  │  └───── /amcl_pose + TF (map -> base_link)
                         ▼  │
                    bt_navigator (Nav2, M6) ──► /cmd_vel_requested ──► velocity_guard (M7) ──► /cmd_vel ──► ros_gz_bridge
                         │
                         └──► /mission/status (std_msgs/String) + CSV report

```

### ROS 2 Interface Contract

| Endpoint | Direction | ROS 2 Type | QoS & Ownership Notes |
| --- | --- | --- | --- |
| `/navigate_to_pose` | Action Client | `nav2_msgs/action/NavigateToPose` | Sole motion interface to Nav2 `bt_navigator`; one active goal at a time |
| `/mission/status` | Publisher | `std_msgs/msg/String` | `RELIABLE` / `TRANSIENT_LOCAL` (depth 10); single-line JSON payload so late subscribers observe current or terminal state |
| `/amcl_pose` | Subscriber | `geometry_msgs/msg/PoseWithCovarianceStamped` | `RELIABLE` / `TRANSIENT_LOCAL` (matches `nav2_amcl`); used for initialization readiness and covariance check |
| `/diagnostics` | Subscriber | `diagnostic_msgs/msg/DiagnosticArray` | `RELIABLE` / `VOLATILE`; verifies `velocity_guard` liveness and non-fault status |
| `/tf`, `/tf_static` | Subscriber (`tf2_ros`) | `tf2_msgs/msg/TFMessage` | Resolves `map -> base_link` for readiness verification and post-goal estimated XY/yaw error |
| `/clock` | Subscriber (via `use_sim_time`) | `rosgraph_msgs/msg/Clock` | `use_sim_time:=true` in simulation; steady wall clock used separately for watchdogs |



### Non-Bypass & Operational Invariants

* **Terminal velocity authority preserved:** `mission_manager` has zero velocity publishers. Prior to dispatching Goal 1, it optionally inspects the ROS graph (`get_publishers_info_by_topic('/cmd_vel')`) to confirm `velocity_guard` is active and sole `/cmd_vel` owner, refusing to start if `require_velocity_guard` is true and `/cmd_vel` is owned directly by Nav2 or an unknown node.
* **No concurrent teleop:** Manual teleoperation must be stopped during autonomous missions. `mission_manager` emits a pre-flight error if more than one publisher is detected on `/cmd_vel_requested`.


* **Explicit start & M9 bringup compatibility:** `mission_manager` executes one mission per invocation and exits cleanly upon reaching a terminal state (`COMPLETED`, `FAILED`, `CANCELED`), never moving the robot automatically on stack bringup. Future `amr_bringup` (`mode:=navigation`) leaves `mission_manager` unlaunched, and `mode:=mission` invokes it only via explicit `start_mission:=true` (or standalone `ros2 run amr_mission mission_manager`) after localization is confirmed.


* **Acyclic dependency boundary:** `amr_mission` depends only on ROS 2 / Nav2 message and client packages — never on `amr_simulation`, `amr_navigation`, `amr_safety`, or `amr_bringup`.



---

## 2. Package & File Structure (`src/amr_mission/`)

Following `PROJECT_CONTEXT.md` §4 and §7, `amr_mission` is an `ament_python` package with strict separation between pure unit-testable mission logic (`mission_logic.py`) and the thin `rclpy` ROS adapter (`mission_manager.py`):

```
src/amr_mission/
├── package.xml                          # ament_python, Apache-2.0
├── setup.py                             # entry_points + data_files (config/, share/amr_mission)
├── setup.cfg                            # develop/install script_dir = $base/lib/amr_mission
├── resource/
│   └── amr_mission                      # ament index resource marker
├── config/
│   └── waypoints.yaml                   # 3 verified warehouse station poses (map frame)
├── amr_mission/
│   ├── __init__.py
│   ├── mission_logic.py                 # Pure Python: YAML schema, quaternion math, FSM, CSV formatter
│   └── mission_manager.py               # rclpy node: NavigateToPose client, TF2, readiness, steady watchdog
└── test/
    ├── test_mission_logic.py            # pytest unit tests (no ROS runtime required)
    └── test_mission_integration.py      # Mock NavigateToPose action server ROS integration tests

```

### Package Manifest & Installation Details

* **`package.xml` (`<exec_depend>`):** `rclpy`, `nav2_msgs`, `geometry_msgs`, `action_msgs`, `std_msgs`, `diagnostic_msgs` (added beyond the initial §7 list to read `velocity_guard` `/diagnostics`), `tf2_ros`, `ament_index_python`, `python3-yaml`.


* **`package.xml` (`<test_depend>`):** `ament_flake8`, `ament_pep257`, `ament_copyright`, `python3-pytest`.


* **`setup.py`:** Installs `resource/amr_mission`, `package.xml`, and `config/waypoints.yaml` into `share/amr_mission/config/`, and registers console script `mission_manager = amr_mission.mission_manager:main`.


* **Configurable node parameters (for M8 tests & M9 bringup):**
* `use_sim_time` (`bool`, default `true`)
* `waypoints_file` (`str`, default `""` → resolves installed `share/amr_mission/config/waypoints.yaml`)
* `report_csv_path` (`str`, default `~/.ros/atlas_missions/mission_<run_id>.csv` — never writes inside `install/`)
* `server_timeout_s` (`float`, default `15.0`, steady wall clock)


* `goal_timeout_s` (`float`, default `120.0`, sim clock)


* `goal_wall_timeout_s` (`float`, default `240.0`, steady wall safety cap for WSL2 RTF stalls)
* `cancel_timeout_s` (`float`, default `10.0`, steady wall clock)
* `max_retries` (`int`, default `0`, allowed range `0..1` per `PROJECT_CONTEXT.md` §6)


* `require_localization` (`bool`, default `true`), `require_velocity_guard` (`bool`, default `true`)
* `max_tf_age_s` (`float`, default `1.0`), `max_amcl_sigma_xy_m` (`float`, default `0.35`), `max_amcl_sigma_yaw_rad` (`float`, default `0.35`), `max_guard_diag_age_s` (`float`, default `2.0`)



---

## 3. Core Algorithms & Asynchronous Race-Condition Handling

### 3.1 Explicit Mission State Machine (`mission_logic.py`)

`mission_logic.py` imports zero ROS libraries so every transition, timeout, retry, and error path is deterministically testable under `pytest`. The FSM implements the canonical `PROJECT_CONTEXT.md` §6 states plus explicit internal `CANCELING` handling so no goal can ever overlap a pending cancellation:

```
                  ┌──────────────────────────────────────────────┐
                  ▼                                              │ (next waypoint)
IDLE ──► WAIT_FOR_SERVER ──► SEND_GOAL ──► NAVIGATING ──► ARRIVED ──► COMPLETED
               │                 │              │
               │ (timeout /      │ (rejected /  ├── (timeout / external cancel / guard fault)
               │  readiness fail)│  disconnect) │        │
               ▼                 ▼              │        ▼
            FAILED ◄────────────────────────────┼─── CANCELING
               ▲                                │        │
               │ (aborted & retries exhausted,  │        ├── (confirmed CANCELED & retry allowed) ──► SEND_GOAL
               │  or unconfirmed cancel)        │        ├── (confirmed CANCELED & external stop)  ──► CANCELED
               └────────────────────────────────┴────────┴── (cancel rejected/timed out) ──────────► FAILED (HALT)

```

* **Canonical external states published on `/mission/status`:** `IDLE`, `WAIT_FOR_SERVER`, `SEND_GOAL`, `NAVIGATING`, `CANCELING`, `ARRIVED`, `COMPLETED`, `FAILED`, `CANCELED`.
* **Retry policy:** Default `max_retries = 0`. When `max_retries = 1`, a retry is permitted **only** after a confirmed terminal `ABORTED` or timeout-induced confirmed `CANCELED` result — never after `REJECTED` (invalid/unreachable frame), external operator cancel, guard/localization fault, server disconnect, or unconfirmed cancellation.


* **Quaternion conversion (`yaw_to_quaternion`):** Rejects non-finite yaw (`NaN`/`±Inf`), wraps yaw to $(-\pi, \pi]$, computes $(x=0, y=0, z=\sin(\psi/2), w=\cos(\psi/2))$, and normalizes defensively so $z^2 + w^2 = 1.0 \pm 10^{-12}$.



### 3.2 Readiness Verification Algorithm (`WAIT_FOR_SERVER`)

Rather than fixed `sleep()` delays (prohibited by `PLAN.md` M9), a non-blocking `10 Hz` steady-clock timer polls readiness until all prerequisites pass or `server_timeout_s` (`15.0 s` steady wall) expires:

1. **Clock readiness (if `use_sim_time=true`):** ROS clock time $> 0$ and observed advancing across ticks.
2. **Action server readiness:** `action_client.server_is_ready()` returns `True` for `/navigate_to_pose`.


3. **Localization readiness (if `require_localization=true`):**
* `tf2_ros.Buffer.can_transform('map', 'base_link', Time())` succeeds and transform stamp age $\le 1.0\text{ s}$ (sim time).
* At least one `/amcl_pose` message received with finite pose, positive-semi-definite covariance, $\sqrt{\sigma_x^2 + \sigma_y^2} \le 0.35\text{ m}$, and $\sigma_\theta \le 0.35\text{ rad}$ (verifies operator ran RViz *2D Pose Estimate* and AMCL converged).


4. **Safety guard readiness (if `require_velocity_guard=true`):**
* Latest `/diagnostics` entry for `velocity_guard` arrived within `2.0 s` steady wall time and reports healthy operational status (not `ERROR` / stale-scan / stale-node fault).
* Graph check confirms `/cmd_vel` has exactly 1 publisher (`velocity_guard`) and `/cmd_vel_requested` has $\le 1$ publisher (no concurrent teleop).



If any prerequisite fails to become ready within `15.0 s`, the FSM transitions directly to `FAILED` (`READINESS_TIMEOUT:<missing_checks>`), logs the diagnostic reason, and exits without sending any goal.

### 3.3 Asynchronous Goal & Cancellation Race-Condition Matrix

To prevent multi-thread deadlocks while keeping watchdogs live even if Gazebo `/clock` freezes, `mission_manager.py` uses a **`SingleThreadedExecutor`** plus a `10 Hz` supervisor timer bound explicitly to **`Clock(clock_type=ClockType.STEADY_TIME)`** (supported in ROS 2 Jazzy `rclpy`). Every goal dispatch increments a monotonic **`attempt_id`** captured by closure in `goal_response_cb`, `feedback_cb`, `result_cb`, and `cancel_response_cb`.

| Asynchronous Race Condition | Deterministic Resolution |
| --- | --- |
| **Goal timeout fires milliseconds before `result_cb` arrives** | Timer moves FSM `NAVIGATING -> CANCELING` and calls `cancel_goal_async()`. If `result_cb(attempt_id)` arrives first with `SUCCEEDED`/`ABORTED`/`CANCELED`, the terminal result immediately finalizes the attempt; the subsequent `cancel_response_cb` sees `attempt_id` already closed and is safely discarded. |
| **Goal accepted late after shutdown or abort** | `goal_response_cb` checks `attempt_id == active_attempt_id` and `state == SEND_GOAL`. If stale and `goal_handle.accepted`, it immediately calls `goal_handle.cancel_goal_async()` as a defensive stop and does not enter `NAVIGATING`. |
| **`cancel_goal_async()` returns `ERROR_GOAL_TERMINATED`** | Goal already finished on the server; stay in `CANCELING` for up to `2.0 s` wall waiting for `result_cb`. If `result_cb` delivers terminal status, process normally; if not, halt as `FAILED (UNCONFIRMED_CANCEL)`. |
| **`cancel_goal_async()` returns `ERROR_NONE`, but `result_cb` never arrives (server hang/crash)** | `cancel_timeout_s` (`10.0 s` wall) expires in `CANCELING` → transition immediately to `FAILED (CANCEL_UNCONFIRMED_TIMEOUT)`, publish operator-intervention alert on `/mission/status`, write CSV row, and halt without sending further goals.

 |
| **Action server disconnects mid-goal (`not server_is_ready()` while `NAVIGATING`)** | Detected by `10 Hz` steady timer after a `2.0 s` debounce (avoids transient DDS discovery blips) → attempt cancel if handle exists, then transition to `FAILED (SERVER_DISCONNECTED)` and halt.

 |
| **Late `feedback_cb` after goal ends or during `CANCELING`** | Discarded immediately because `attempt_id != active_attempt_id` or `state != NAVIGATING`. |
| **SIGINT (`Ctrl+C`) received mid-mission** | Signal handler sets an atomic `cancel_requested` flag (never calls `rclpy` inside the OS signal handler); the `10 Hz` steady timer detects the flag, transitions `NAVIGATING -> CANCELING`, awaits confirmed terminal `CANCELED` (bounded by `cancel_timeout_s`), flushes CSV, publishes `CANCELED`, and shuts down cleanly. |
| **Dual-clock timeout skew under WSL2 ~0.55–0.67 RTF** | Per-goal deadline uses `120.0 s` simulated elapsed time (fair to real navigation progress under reduced RTF) backed by a `240.0 s` steady wall safety cap (detects frozen `/clock`). |

### 3.4 Status Publishing, Estimated Error & CSV Report Format

* **`/mission/status` payload:** Single-line JSON emitted on every state transition and throttled to `1 Hz` during `NAVIGATING`, containing `run_id`, `state`, `waypoint_id`, `waypoint_index`, `total_waypoints`, `attempt`, `distance_remaining_m`, `sim_elapsed_s`, `wall_elapsed_s`, and `reason`.
* **Estimated final pose error:** Upon terminal `SUCCEEDED`, `mission_manager` looks up `map -> base_link` in TF2 and computes `estimated_final_xy_error_m` $= \sqrt{(x - x_g)^2 + (y - y_g)^2}$ and `estimated_final_yaw_error_rad` $= \vert{}\text{wrap}(\psi - \psi_g)\vert{}$. This value is explicitly labeled **estimated** (derived from AMCL TF, not Gazebo ground truth) per `PLAN.md`. Offline benchmark scripts may separately compute true error against Gazebo `PoseArray` using M5's frozen `m5_map_world_alignment.json` transform.


* **CSV schema (one flushed row per goal attempt, atomic append):**
`run_id,waypoint_id,waypoint_name,attempt,goal_x,goal_y,goal_yaw,start_sim_s,end_sim_s,start_wall_iso,end_wall_iso,sim_duration_s,wall_duration_s,result,retry_count,estimated_final_xy_error_m,estimated_final_yaw_error_rad,notes`



---

## 4. Waypoint YAML Schema & Mandatory Verification Workflow (`M8.2`)

**No coordinates are invented here.** In `M8.2`, the three stations (`station_a`, `station_b`, `station_c`) must be measured against the saved `warehouse.pgm` (`164 × 124`, `0.05 m/cell`, origin `[-4.136, -3.101, 0]`) and live `/global_costmap/costmap`, then visually confirmed in RViz2 before committing `config/waypoints.yaml`.

### YAML Schema (`config/waypoints.yaml`)

```yaml
frame_id: map
stations:
  - id: station_a
    name: "East Central Inspection Bay"
    x: <VERIFIED_IN_M8_2>
    y: <VERIFIED_IN_M8_2>
    yaw: <VERIFIED_IN_M8_2_RAD>
  - id: station_b
    name: "North Corridor Inspection Bay"
    x: <VERIFIED_IN_M8_2>
    y: <VERIFIED_IN_M8_2>
    yaw: <VERIFIED_IN_M8_2_RAD>
  - id: station_c
    name: "South Corridor Inspection Bay"
    x: <VERIFIED_IN_M8_2>
    y: <VERIFIED_IN_M8_2>
    yaw: <VERIFIED_IN_M8_2_RAD>

```

### Mandatory M8.2 Station Selection & Automated Validation Procedure

1. **Candidate search regions (derived from `warehouse.sdf` geometry only — not final coordinates):**
* `station_a`: East central aisle (`2.10 m` wide).


* `station_b`: North outer corridor (`1.35 m` wide), reachable through the `1.20 m` north cross-aisle or east/west ends.


* `station_c`: South outer corridor (`1.35 m` wide), requiring multi-turn routing around `shelf_south`.




2. **Programmatic clearance check (`validate_waypoints` in `mission_logic.py` + M8.2 diagnostic check):**
* Reject any YAML where `frame_id != "map"`, station count `< 1`, duplicate `id`, missing fields, or non-finite `x`/`y`/`yaw`.
* Map every candidate `(x, y)` to pixel `(col, row)` in `warehouse.pgm`: assert pixel is `FREE` (`>= 250`), belongs to the connected spawn flood-fill component (`16,708` cells from M4.4), and every cell inside a `0.35 m` clearance disk (exceeding Atlas's `0.29 m` circumscribed footprint radius + `0.049 m` M5 loop RMSE) is `FREE`.


* Query `/global_costmap/costmap` during live M6/M7 bringup and verify cell cost at each station is `0` (strictly below `INSCRIBED_INFLATED_OBSTACLE`).
* Verify consecutive Euclidean leg length $\ge 2.0\text{ m}$.


3. **Visual verification:** Plot markers or send single-pose inspection in RViz2 on the saved map + global costmap and capture a screenshot before freezing `config/waypoints.yaml`.



---

## 5. Task-by-Task Breakdown (`TASKS.md` Alignment)

| Task | Scope & Files | Deliverables & Verification Gate |
| --- | --- | --- |
| **M8.1** | Scaffold `src/amr_mission/` (`package.xml`, `setup.py`, `setup.cfg`, `resource/amr_mission`, `amr_mission/__init__.py`, stub `mission_manager.py`, placeholder `config/waypoints.yaml`). | Clean Jazzy 2-worker `colcon build --packages-select amr_mission`; `ros2 pkg prefix amr_mission` and `ros2 run amr_mission mission_manager --help` resolve; linters (`flake8`, `pep257`, `copyright`) pass. |
| **M8.2** | Measure and freeze 3 stations in `config/waypoints.yaml`; implement strict YAML schema validator in `mission_logic.py`. | Programmatic `warehouse.pgm` + `/global_costmap/costmap` `0.35 m` free-disk check passes for all 3 stations; invalid YAML fixtures rejected; RViz visual map check recorded. |
| **M8.3** | Implement pure `amr_mission/mission_logic.py` and `test/test_mission_logic.py`. | `pytest` passes 100% of unit cases: YAML validation, `yaw_to_quaternion` normalization/wrapping, all FSM transitions, retry policy, dual-clock timeout math, race-condition `attempt_id` guards, and CSV row formatting. |
| **M8.4** | Implement `rclpy` `NavigateToPose` client, TF2 lookup, readiness gating, and sequential goal execution in `amr_mission/mission_manager.py`; add mock-server ROS tests in `test/test_mission_integration.py`. | Mock action server tests pass: server discovery, sequential 3-goal `SUCCEEDED` with zero overlapping goals, live feedback forwarding, and rejection of uninitialized localization or bypassed `velocity_guard`. |
| **M8.5** | Add timeout/cancel confirmation, server-disconnect handling, retry caps, `/mission/status` publisher, and CSV writer to `mission_manager.py`; extend `test/test_mission_integration.py`. | Mock-server fault tests pass: server unavailable timeout (`15 s` scaled in test), rejected/aborted goal, goal timeout → confirmed cancel, unconfirmed cancel → immediate halt (next goal never sent), SIGINT graceful cancel, valid `/mission/status` and CSV rows. |
| **M8.6** | End-to-end 3-station autonomous warehouse mission in Gazebo Harmonic with M5 AMCL + M6 Nav2 + M7 `velocity_guard` active and zero teleop. | Automated Gazebo integration test completes `station_a -> station_b -> station_c` sequentially with `velocity_guard` sole `/cmd_vel` publisher, zero observed collisions, accurate CSV & `/mission/status` output, and clean `SIGINT` shutdown. |
| **M8.G** | Gate M8 closure. | Archive `colcon test` / `pytest` output, Gazebo integration logs, sample mission CSV, `/mission/status` capture, RViz/demo video of 3-station patrol, and update `TASKS.md` / `AI_HANDOFF.md` prior to owner-approved commit. |



---

## 6. Verification Plan & Measurable Acceptance Criteria

### 6.1 Unit Test Suite (`test/test_mission_logic.py`, Pure `pytest`)

* **U1 — YAML Validation:** Valid 3-station YAML loads cleanly; missing keys, wrong `frame_id`, `NaN`/`Inf` coordinates, duplicate station IDs, or empty station list raise explicit validation errors.
* **U2 — Quaternion & Angle Math:** `yaw = 0, ±π/2, ±π, 3π` produce unit quaternions ($\vert{}q\vert{} = 1 \pm 10^{-9}$) matching analytical `(0, 0, sin(ψ/2), cos(ψ/2))`; non-finite yaw rejected.
* **U3 — Nominal FSM:** `IDLE -> WAIT_FOR_SERVER -> SEND_GOAL -> NAVIGATING -> ARRIVED` loops cleanly across 3 stations to `COMPLETED` with exactly 1 active goal at any step.
* **U4 — Fault & Retry FSM:** `max_retries=0` transitions to `FAILED` on first `ABORTED`; `max_retries=1` retries exactly once after confirmed terminal `ABORTED` or confirmed timeout `CANCELED`, then terminates `FAILED` on second failure; `REJECTED` never retries.
* **U5 — Race-Condition Determinism:** Stale `attempt_id` feedback/results/cancel responses are ignored; result arriving during `CANCELING` resolves cleanly; unconfirmed cancel deadline transitions to terminal `FAILED (CANCEL_UNCONFIRMED_TIMEOUT)` and emits zero subsequent `SendGoal` commands.
* **U6 — CSV Serialization:** Header and rows contain real numeric sim/wall durations, retry counts, estimated XY/yaw errors, and failure notes without `None`/`NaN` corruption.

### 6.2 Mock-Server ROS Integration Tests (`test/test_mission_integration.py`)

Run in isolated `ROS_DOMAIN_ID` without Gazebo (fast, deterministic, CI-friendly):

* **I1 — Server Unavailable:** No action server running → transitions to `FAILED (SERVER_TIMEOUT)` within configured timeout (`±0.5 s` wall).
* **I2 — Nominal 3-Station Mock:** Fake `NavigateToPose` server streams feedback and succeeds after `0.3 s` → `mission_manager` asserts strictly sequential execution (never `>1` concurrent active goal), publishes all transitions on `/mission/status`, writes 3 `SUCCEEDED` CSV rows, and exits `rc=0`.
* **I3 — Rejected & Aborted Goals:** Mock server rejects Station 1 or aborts Station 2 → mission halts cleanly in `FAILED` without dispatching Station 3.
* **I4 — Timeout + Confirmed Cancel:** Mock server hangs on Station 2 → `mission_manager` sends cancel on timeout, mock acknowledges and returns `CANCELED`, `mission_manager` confirms terminal state, logs `CANCELED_TIMEOUT`, and exits cleanly.
* **I5 — Unconfirmed Cancel / Server Drop:** Mock server accepts cancel but never resolves result → `mission_manager` trips `cancel_timeout_s`, transitions to `FAILED (CANCEL_UNCONFIRMED_TIMEOUT)`, halts immediately (Station 3 never sent), and exits non-zero.
* **I6 — Guard & Localization Gate:** Missing `/amcl_pose` or missing `velocity_guard` `/diagnostics` blocks dispatch and fails closed at readiness timeout.

### 6.3 Automated Gazebo Harmonic Integration Test (`M8.6`)

Launch T1 `amr_simulation/simulation.launch.py world:=warehouse gui:=false rviz:=false`, T2 `amr_navigation/localization.launch.py`, T3 `amr_navigation/navigation.launch.py` (which already launches `amr_safety/velocity_guard` by default with `cmd_vel_topic:=/cmd_vel_requested` — do **not** launch a second `velocity_guard` process), initialize AMCL via `/initialpose` + ordinary motion nudge (no `/request_nomotion_update`), confirm zero teleop, then run `ros2 run amr_mission mission_manager --ros-args -p use_sim_time:=true`.

| Criterion | Measurable Pass Threshold |
| --- | --- |
| **Velocity authority** | Exactly 1 publisher on `/cmd_vel` (`/velocity_guard`); `mission_manager` has 0 velocity publishers. |
| **Sequential completion** | All 3 stations (`station_a`, `station_b`, `station_c`) reach terminal `SUCCEEDED` in order; max concurrent active goals `== 1`. |
| **Goal accuracy (estimated & aligned)** | Estimated XY error (from `map -> base_link` TF in CSV) `≤ 0.25 m` and yaw `≤ 0.25 rad` per station; offline Gazebo ground-truth check (via frozen M5 alignment) confirms zero observed collisions. |
| **Timing & boundedness** | Each leg finishes within `120 s` sim (`240 s` wall); both `sim_duration_s` and `wall_duration_s` recorded in CSV. |
| **Fault test in live sim** | Separate bounded run with blocked station or short goal timeout (`10 s`) triggers confirmed `CANCELED`/`ABORTED`, halts robot (`|v| < 0.015 m/s`, `|w| < 0.015 rad/s`), writes failure CSV row, and stops without dispatching subsequent waypoints. |
| **WSL2 health & shutdown** | Zero OOM kills, WSL memory `< 80%`, `mission_manager` exits cleanly (`rc=0` on `COMPLETED`), and stack PID-only `SIGINT` leaves `0` surviving processes. |
| **Regression preservation** | `colcon build --parallel-workers 2` and `colcon test` pass across all packages (`amr_description`, `amr_simulation`, `amr_navigation`, `amr_safety`, `amr_mission`) with `0` errors/failures. |

---

## 7. ChatGPT M8 Review Corrections (Required Before Implementation)

| Issue | Required Correction |
| --- | --- |
| **Duplicate safety guard** | `navigation.launch.py` already launches `velocity_guard` by default; do not launch an additional guard process (fixed in §6.3 above). |
| **Guard readiness** | Accept healthy `IDLE_CMD_TIMEOUT` (`OK`, fresh diagnostics) before mission start; otherwise the mission could never begin. |
| **Cancellation race** | A late `SUCCEEDED` result after an operator stop or safety fault must never dispatch another waypoint. |
| **Pending goal acceptance** | Keep the executor alive for bounded cancellation handling when shutdown occurs before goal acceptance (`goal_response_cb` pending). |
| **Localization readiness** | Check actual `/amcl_pose` message freshness, covariance, and `map -> base_link` TF validity continuously throughout the mission, not only at startup. |
| **Incomplete fault criterion** | Completed the §6.3 live-sim fault-test acceptance criterion row above. |