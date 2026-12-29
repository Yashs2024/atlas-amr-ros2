# Atlas AMR — Release Readiness Checklist (Pre-v1.0.0)

Status as of **M9.6 (2026-12-29)**. Do **not** tag `v1.0.0` until M9.7 and M9.G are completed and approved by the project owner.

## Completed Milestones

- [x] **M0** — ROS 2 Jazzy, Gazebo Harmonic, WSL2 environment & repository setup
- [x] **M1** — Robot description (`amr_description`), URDF/Xacro, inertias, TF tree
- [x] **M2** — Differential-drive physics, bridge, odometry & motion validation
- [x] **M3** — 360° planar LiDAR & `warehouse.sdf` simulation
- [x] **M4** — SLAM Toolbox mapping & saved `warehouse.{yaml,pgm}` map
- [x] **M5** — AMCL localization & frozen perimeter-aligned map-to-world transform
- [x] **M6** — Nav2 single-goal navigation, obstacle avoidance & replanning (8/8 corrected suite)
- [x] **M7** — C++17 `velocity_guard` safety gate, unit tests & live stopping validation (`16aca45`)
- [x] **M8** — Python `mission_manager`, verified 3-station patrol & timeout cancel (`8060bab`)
- [x] **M9.1–M9.2** — Unified `amr_bringup` package, shutdown race fix, `guard_params_file` forwarding & 2× restart validation (`3f550ab`)
- [x] **M9.3** — Clean isolated-overlay build (`6/6` packages), `rosdep` audit & `121`-test regression gate (`141bbd8`)
- [x] **M9.5** — Controlled A/B/C/D WSL2 performance characterization & root-cause analysis (`423ff76`)
- [x] **M9.6** — README, architecture guide (8 Mermaid diagrams), quickstart & release readiness docs (`d8110de`)
- [ ] **M9.7 (PARTIAL, committed at `045fbde`)** — `DEMO_GUIDE.md`, `PORTFOLIO.md`, `INTERVIEW_GUIDE.md` (32 Q&As) and asset manifest complete; **manual demo video, 3 screenshots, and live Mermaid visual rendering check pending owner action**.
- [ ] **M9.G (CONDITIONAL, uncommitted)** — Final audit complete ([FINAL_RELEASE_AUDIT.md](FINAL_RELEASE_AUDIT.md), [RELEASE_NOTES.md](RELEASE_NOTES.md)); awaiting owner review/approval before tagging `v1.0.0`.

## Partial Acceptance & Open Issues

- [ ] **M9.4 Benchmark (partial, committed at `c926640`):** `9/10` (`90.0%`) nominal missions, `28/30` planned waypoints, `28/28` reached goals within tolerance (`0.25 m / 0.25 rad`). Open items preserved honestly:
  - `ep_07` failed on `SCAN_STALE` (`scan_age > 0.50 s` wall during transient WSL2 stall; recovered `0.99 s` later).
  - `ep_10` required `lifecycle_manager` `SIGKILL (-9)` after `10.0 s` `SIGTERM` timeout (upstream Jazzy; `0` survivors).
  - Fault runs F2/F3 hit upstream Jazzy `planner_server` `SIGABRT (-6)` when interrupted mid-`on_activate` without `/initialpose`.
- [ ] **Headless RTF target (`PLAN.md` `0.55`):** Config A achieved mean **`0.522`** (`2/3` trials `>= 0.55`) on Ryzen 5 5500U WSL2; RViz/GUI modes (`0.351` / `0.426` / `0.304`) are below `0.55`.
- [ ] **Upstream `ament_cppcheck` skips:** `5` checks skipped by ROS 2 Jazzy due to `cppcheck 2.13.0` performance issues (direct `cppcheck --library=googletest` passes with `0` errors / `0` warnings).
- [ ] **Hardware / contact sensors:** Simulation-only validation; LiDAR minimum range serves as a collision proxy.

## Remaining Work

### M9.7 — Portfolio Demo & Final Packaging
- [ ] Record 60–90 s demo video (URDF/TF → Gazebo scan → map → AMCL → RViz Nav2 goal/obstacle → 3-station mission → `velocity_guard` tests/diagnostics).
- [ ] Link final demo video in `README.md` (currently noted as planned for M9.7).
- [ ] Archive representative compact CSV, map, and screenshots; ensure no large bags or credentials exist.
- [ ] Verify resume bullets describe only measured results.

### M9.G — Final Release Gate
- [ ] Owner review of partial M9.4 items, WSL2 RTF limits, and M9.7 deliverables.
- [ ] Confirm clean working tree, passing regression suite, and pushed `main` branch.
- [ ] Tag release (proposed `v1.0.0`) **only** after explicit owner approval.
