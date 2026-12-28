# Hydrogen M2 Investigation Report

**Date:** 2026-12-28
**Scope:** Independent investigation of `ai_reviews/CLAUDE_M2_REVIEW.md` findings on ROS 2 Jazzy + Gazebo Harmonic (`8.11.0`, `ros_gz` `1.0.22`) in clean Jazzy environments without modifying production URDF, wheel separation, collision geometry, plugins, or launch files.

---

## 1. Preserved Diagnostic Scripts and Evidence Files

All scripts are under `docs/diagnostics/` and outputs under `docs/results/`:
- `docs/diagnostics/analyze_m25_csv.py` — rest-to-rest analysis of `docs/results/m25_motion_2026-12-28.csv`, `/tmp/atlas-m25.ziHvLkar/raw.json`, and `teleop_raw.json`
- `docs/diagnostics/check_shutdown_and_rates.py` → `docs/results/m2_shutdown_cycles.csv` (PID-only `SIGINT`, 3 headless + 3 GUI cycles)
- `docs/diagnostics/diag_rates_and_pgroup.py` → `docs/results/m2_pgroup_shutdown_cycles.csv` (process-group `SIGINT`, 3 headless + 3 GUI cycles)
- `docs/diagnostics/diag_360_rotations.py` → `docs/results/m2_360_rotations_summary.csv`, `docs/results/m2_360_rotations_timeseries.csv`
- `docs/diagnostics/diag_cmd_comparison.py` → `docs/results/m2_cmd_comparison_summary.csv`, `docs/results/m2_cmd_comparison_timeseries.csv`
- `docs/diagnostics/diag_motion_suite.py` → `docs/results/m2_motion_suite_summary.csv`, `docs/results/m2_motion_suite_timeseries.csv`
- `docs/diagnostics/diag_wheel_physics_scratch.py` → `docs/results/m2_scratch_wheel_physics_summary.csv`, `docs/results/m2_scratch_wheel_physics_timeseries.csv` *(incomplete — see Section 4)*

---

## 2. Actual Results (Observed Measurements)

### 2.1 Original M2.5 CSV & Raw Log Re-Analysis (`m25_motion_2026-12-28.csv`, `raw.json`, `teleop_raw.json`)
Rest-to-rest calculations (pairing `<move>` + `<move>_stop` with unwrapped step-by-step yaw differences):
- **Straight segments (`raw.json` & `teleop_raw.json`):** `0.000%` to `0.001%` XY error across `forward` (`0.18630 m`), `reverse` (`0.19125 m`), `max_forward` (`0.32250 m`), `max_reverse` (`0.32325 m`), `key_reverse` (`0.08505 m`), `keyboard_repeat/key_forward` (`0.14145 m`), and `keyboard_repeat/key_reverse` (`0.10905 m`).
- **Original scripted spins (`raw.json`):** `+0.366%` to `+0.476%` yaw magnitude error (`eff_sep = 0.3413–0.3416 m`; `ccw`: `+0.65250` vs `+0.64941 rad`; `cw`: `-0.66200` vs `-0.65889 rad`; `max_ccw`: `+1.05520` vs `+1.05135 rad`; `max_cw`: `-0.91120` vs `-0.90732 rad`) with `7.2–10.6 mm` XY span (`3.9–6.3 mm` net drift).
- **Original keyboard spins (`raw.json` & `teleop_raw.json`):**
  - `direct/key_ccw`: `+0.25100` vs `+0.22757 rad` (**`+10.294%`**, `eff_sep = 0.37500 m`, `0.000 mm` XY drift).
  - `direct/key_cw`: `-0.23800` vs `-0.21579 rad` (**`+10.294%`**, `eff_sep = 0.37500 m`, `0.000 mm` XY drift).
  - `keyboard_repeat/key_ccw`: `+0.54650` vs `+0.49549 rad` (**`+10.294%`**, `eff_sep = 0.37500 m`, `0.000 mm` XY drift).
  - `keyboard_repeat/key_cw`: `-0.58450` vs `-0.53660 rad` (**`+8.927%`**, `0.000 mm` drift during `key_cw`, then `1.25 mm` XY shift during `key_cw_stop`).
  - Note: `teleop_raw.json` continued in the same simulation state left at `world_yaw = +0.14633 rad` (`8.4°`) from `raw.json`, rather than from a fresh spawn.

### 2.2 New Controlled 360° Rotations vs Original 10% Yaw Error (`m2_360_rotations_summary.csv`)
Using timestamped Gazebo ground truth (`Pose_V -> geometry_msgs/msg/PoseArray`, dynamically verified `pose[1] == "atlas"`, which preserves outer `header.stamp` unlike `TFMessage`) and unwrapped yaw integration across `±π`:

| Maneuver | Odom Δyaw (rad) | GT Δyaw (rad) | Error (rad / %) | Eff. Sep (m) | Net Drift (m) | XY Orbit Span (m) | Max Pitch (°) |
|---|---|---|---|---|---|---|---|
| `ccw_360_1` | +6.07300 | +6.09102 | -0.01802 (-0.296%) | 0.33899 | 0.00740 | 0.02150 | 0.000057 |
| `ccw_360_2` | +6.28400 | +6.29934 | -0.01534 (-0.244%) | 0.33917 | 0.01426 | 0.02168 | 0.000000 |
| `ccw_360_3` | +6.28150 | +6.29830 | -0.01680 (-0.267%) | 0.33909 | 0.01104 | 0.02178 | 0.000000 |
| `cw_360_1` | -6.28200 | -6.29994 | +0.01794 (-0.285%) | 0.33903 | 0.00904 | 0.02188 | 0.000000 |
| `cw_360_2` | -6.28300 | -6.29871 | +0.01571 (-0.249%) | 0.33915 | 0.01409 | 0.02221 | 0.000000 |
| `cw_360_3` | -6.28250 | -6.29827 | +0.01577 (-0.250%) | 0.33915 | 0.01241 | 0.02171 | 0.000000 |

*(Note: `ccw_360_1` reached `6.073` instead of `6.283 rad` because the very first `/cmd_vel` command experienced ~0.25 s startup bridge latency.)*

**Key distinction from original M2.5 10% error:**
- Original M2.5 keyboard spins **under-rotated** Gazebo relative to odometry by **`+8.93%` to `+10.294%`** (`|odom| > |gt|`, `eff_sep = 0.37500 m`) with **zero** (`0.000 mm`) XY drift.
- New controlled 360° spins **over-rotated** Gazebo slightly relative to odometry by **`-0.244%` to `-0.296%`** (`|odom| < |gt|`, `eff_sep ≈ 0.3391 m`) while orbiting in a **`21.5–22.2 mm` XY span** (`7.4–14.3 mm` net drift). The `10.294%` error did not recur in the new fresh runs.

### 2.3 Keyboard vs Scripted Command Comparison (`m2_cmd_comparison_summary.csv`)
Tested at identical speed (`±0.5 rad/s`), DiffDrive acceleration (`1.5 rad/s²`), duration (`4.00 s` sim time), and publishing pattern (`20 Hz` 111 msgs vs `1-shot` 2 msgs vs PTY `teleop_twist_keyboard` 2 msgs):
- **Before linear motion (`yaw ≈ 0`):** All three methods matched to 4 decimal places (`-0.248%` CCW, `-0.262%` CW; `eff_sep = 0.33916 / 0.33911 m`; `16.06–16.11 mm` XY orbit span).
- **After `0.15 m/s` forward + reverse linear motion:** All three methods shifted simultaneously to **`-1.10%` to `-1.53%`** (`eff_sep = 0.3348–0.3363 m`) with XY orbit span dropping to `4.7–6.2 mm` (`post_script_20hz`: `-1.11% / -1.10%`; `post_script_1shot`: `-1.21% / -1.53%`; `post_teleop_1shot`: `-1.25% / -1.53%`).

### 2.4 Straight 2 m, Combined Motion, and Over-Limit Tests (`m2_motion_suite_summary.csv`)
- **2 m straight:** `straight_2m_fwd` (`+0.25 m/s, 8.0 s`): `1.92100 m` (initial packet latency) vs `1.92100 m` GT (`0.00000 m` local XY error, peak pitch `0.000057°`); `straight_2m_rev` (`-0.25 m/s, 8.0 s`): `2.00025 m` vs `2.00025 m` GT (`0.00000 m` error, `0.00000 rad` yaw error).
- **Combined linear/angular (`4.0 s`):**
  - `comb_025_p08` (`+0.25, +0.8`): `odom_dyaw = +3.19920`, `gt_dyaw = +3.28498` (**`-2.611%`**), `22.98 mm` local end XY error (`peak jvel_R = 7.72 rad/s`).
  - `comb_025_m08` (`+0.25, -0.8`): `-3.20080` vs `-3.19492` (`+0.184%`), `9.62 mm` XY error.
  - `comb_015_p05` (`+0.15, +0.5`): `+2.00000` vs `+1.99925` (`+0.038%`), `9.43 mm` XY error.
  - `comb_015_m05` (`+0.15, -0.5`): `-1.99950` vs `-2.04214` (**`-2.088%`**), `20.52 mm` XY error.
- **Over-limit commands (`2.5 s`):** `(1.0, 0.0)`, `(0.0, 2.0)`, `(1.0, 2.0)`, `(-1.0, -2.0)` all clamped cleanly by `DiffDrive` to `±0.250 m/s` and `±0.800 rad/s`; peak pitch `0.000001°`.

### 2.5 Start/Stop Cycles (`m2_shutdown_cycles.csv`, `m2_pgroup_shutdown_cycles.csv`)
- **PID-only `SIGINT` (`proc.send_signal(SIGINT)` — non-TTY / scripted launch stop):** `6/6` cycles (3 headless, 3 GUI) timed out after 5 s, escalated to `SIGTERM` (`exit -15` on `gazebo-1`), and **left orphan Gazebo processes running in every cycle** (`1` survivor per headless cycle: `gz sim -r -s`; `3` survivors per GUI cycle: `gz sim -r`, `gz sim server`, `gz sim gui`).
- **Process-group `SIGINT` (`os.killpg(SIGINT)` — interactive terminal Ctrl-C):** `6/6` cycles exited cleanly via `SIGINT` (`exit -2` on `gazebo-1`) in `0.265–0.266 s` (headless) and `0.767–0.920 s` (GUI) with zero `SIGTERM` escalation and `0` surviving processes.

### 2.6 Rates, RTF, Pitch, Drift, and SDF Verification
- **Topic rates (during `diag_360_rotations.py`):** `/joint_states` published at **`990.01 Hz` sim (`962.82 Hz` wall)** (`85,048` msgs over `~88 s`, once per 1 ms physics step — `<update_rate>25</update_rate>` is ignored by Harmonic `JointStatePublisher`; `robot_state_publisher` separately throttles `/tf` to `20 Hz`, which hid this in `view_frames`); `/odom` at `25.00 Hz` sim (`24.36 Hz` wall); `/clock` at `997.30 Hz` sim (`970.01 Hz` wall); `/diag_gt_poses` (`PoseArray`) at `59.62 Hz` sim (`58.02 Hz` wall).
- **Real-time factor (RTF):** `0.9725–1.0006` across `diag_360_rotations.py` (`0.9981–0.9993` in `diag_motion_suite.py`; `1.0418 / 0.9542 / 1.1132` instantaneous samples at rest).
- **Pitch & stability:** Peak pitch `0.000057°` across all maneuvers; zero tipping or visible instability.
- **Converted SDF (`gz sdf -p`):** Identical to `/tmp/atlas-m22-gazebo.sdf` (`4.30 kg` lumped `base_link`, `0.35 kg` per wheel, caster `mu=0.01`, wheels `mu=1.0`, `wheel_separation=0.34`).

---

## 3. Confirmed Issues

1. **Orphan `gz sim` processes on non-TTY `SIGINT`/`SIGTERM` (Claude A1 confirmed):** `ros_gz_sim`'s `gz_sim.launch.py` spawns `ruby .../gz sim` via `ExecuteProcess(..., shell=True)`, while ROS 2 `ExecuteLocal` signals only the direct child PID (`sh`). When `SIGINT` targets only `ros2 launch` (non-TTY/IDE/script stop), `SIGTERM` kills `sh`/`ruby` while leaving `gz sim` server/GUI alive (`6/6` failures).
2. **`/joint_states` 1 kHz publication:** `gz-sim-joint-state-publisher-system` publishes at the 1 ms physics step (~1 kHz) despite `<update_rate>25</update_rate>`.
3. **History-dependent and combined-motion yaw/XY discrepancy (C1 partially confirmed, nuanced):**
   - Command source and frequency (`teleop_twist_keyboard` vs scripted 1-shot vs 20 Hz) are **confirmed NOT the cause** — all three produced identical results before and after linear motion.
   - However, the same unmodified `0.035 m` cylinder wheel geometry exhibits multiple effective-separation/drift regimes (`eff_sep = 0.375 m` / `+10.294%` / `0 mm` drift in original M2.5; `0.339 m` / `-0.25%` / `22 mm` span in fresh 360° runs; `0.335 m` / `-1.5%` / `5 mm` span post-linear motion; up to `-2.611%` yaw and `23.0 mm` XY error in combined arcs exceeding Claude's proposed `≤2%` yaw threshold).
4. **Teleop & DiffDrive operational caveats:** Jazzy `teleop_twist_keyboard` (`2.4.1`) defaults to `speed=0.5, turn=1.0` (exceeding robot bounds), publishes single-shot per keypress (first message vulnerable to DDS discovery loss), and `DiffDrive` holds the last command indefinitely without a timeout.
5. **Documentation consistency:** `TASKS.md` still shows `M0.G` as `IN_PROGRESS` despite M1 commit `145c5ff`, and `M2.3–M2.5` numbering differs from `ai_reviews/M2_plan.md`.

---

## 4. Unproven Hypotheses & Incomplete Experiments

- **Unproven: Exact contact-edge mechanism & narrow `0.004 m` cylinder fix (Claude C1):** Whether the `10.294%` M2.5 event came from symmetric outer-edge contact (`y = ±0.1875 m -> 0.375 m`), and whether a `0.004 m` narrow collision cylinder eliminates both `10.294%` and the `-0.25%` to `-2.61%` / `22 mm` orbit regimes, remain **unproven**.
- **Unproven: Friction (`mu`) and sphere-collision sensitivity, and measured caster normal force (N).**
- **Incomplete experiment (`diag_wheel_physics_scratch.py`):** Ran across `prod_35mm`, `narrow_4mm`, `sphere_50mm`, and `prod_35mm_mu05` in `/tmp/atlas_scratch`, but logged zero commanded motion and zero contact data (`nan` / `0.0 N`) because (a) `parameter_bridge` mapped `/cmd_vel` to GZ `/cmd_vel` instead of `/model/atlas/cmd_vel`, and (b) Gazebo Harmonic scoped `<sensor type="contact">` topics to `/world/empty_warehouse/model/atlas/link/.../sensor/.../contact` rather than `/scratch/...`. Live contact topic names were confirmed via `gz topic -l`, and further scratch testing was stopped safely per owner directive.

---

## 5. Minimal Recommended Fixes (Proposed Only — Nothing Modified)

1. **Validate narrow wheel collision in scratch before any URDF edit:** Repair only the bridge topic (`/model/atlas/cmd_vel`) and scoped contact sensor topics in `docs/diagnostics/diag_wheel_physics_scratch.py`, run the 4-variant test (`prod_35mm`, `narrow_4mm`, `sphere_50mm`, `prod_35mm_mu05`) to observe actual contact coordinates `(y_L, y_R)`, caster force, 360° rotations, post-linear spins, and combined arcs. Only if `narrow_4mm` removes the regime shifts/errors and passes proposed thresholds (`≤2%` yaw, `≤1%` distance), request owner approval to change wheel `<collision>` length in `amr.urdf.xacro` (and document visual≠collision exception in `test_urdf.py`).
2. **Fix non-TTY launch shutdown (A1):** Avoid `gz_sim.launch.py`'s orphaned `shell=True` -> `ruby` child chain—for example, launch headless server via `ros_gz_sim`'s `gz_server.launch.py` (`GzServer` `Node`, `shell=False`) and/or ensure process-group cleanup on shutdown—then re-verify 3 headless + 3 GUI cycles with `pgrep`.
3. **Accept or document 1 kHz `/joint_states`:** Keep `JointStatePublisher` as-is (since `robot_state_publisher` already throttles `/tf` to ~20 Hz) or note Harmonic's `<update_rate>` behavior as a known simulator limitation.
4. **Update M2 gate & tracking docs:** Close stale `M0.G` status in `TASKS.md`, note `M2_plan.md` vs `TASKS.md` mapping, and complete M2.G video + commit only after C1 and A1 are resolved and retested.
