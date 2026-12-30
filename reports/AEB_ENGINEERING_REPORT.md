# Autonomous Vehicle Emergency-Braking & Safety Engineering Report

Branch: `autopilot-phase1` (base commit `d8cbd6f`, saved locally — not committed or pushed).  
**Disclaimer:** Virtual simulation evaluation only. All parameters and results are simulation-only and not validated for real vehicles.

## Final Validated Full 220-Drive Benchmark (`--runs 220 --seed-offset 0`)

| Metric | Phase 0.5 (`reports/phase05_baseline.json`) | Pre-Fix Working Tree (`aeb_benchmark_220_prefix.json`) | `extra=0.0 m` (`aeb_benchmark_220_standoff_0.0.json`) | `extra=1.2 m` (`aeb_benchmark_220_standoff_1.2.json`) | **Final `extra=1.6 m` (`aeb_benchmark_220_final.json`)** | `extra=2.1 m` (`aeb_benchmark_220_standoff_2.1.json`) |
|---|---:|---:|---:|---:|---:|---:|
| Total collisions | 42 | 20 | 22 | 20 | **20** | 22 |
| Pedestrian collisions | 37 | 19 | 22 | 19 | **19** | 21 |
| Vehicle collisions | 5 | 1 | 0 | 1 | **1** (`seed 120`) | 1 |
| Missed AEB (moving forward) | 6 | 0 | 0 | 0 | **0** | 0 |
| Missed AEB (stopped side/rear) | 3* | 2* | 22 | 19 | **19** | 21 |
| False AEB episodes (ticks) | 84 (422t) | 172 (439t) | 48 (119t) | 43 (121t) | **42 (106t)** | 35 (98t) |
| Route completion (avg progress) | 77.73% (86.96%) | 85.45% (91.34%) | 84.55% (91.11%) | 85.45% | **85.45% (91.61%)** | 84.55% (91.36%) |
| Stuck > 30 s | 2 | 1 | 1 | — | **1** | 1 |
| Jerk <= 2.5 m/s^3 (all / moving) | 85.03% / 82.66% | — / 82.03% | 85.34% / 82.06% | — | **85.77% / 82.37%** | 85.85% / 82.46% |
| Mean lat error (all / moving) | 0.120 / 0.124 m | 0.049 m | 0.049 / 0.050 m | — | **0.047 / 0.049 m** | 0.047 / 0.049 m |
| Steering reversals / km | 10.5 | 10.1 | 10.1 | — | **10.0** | 9.9 |
| Control-loop p95 latency (YOLO excl.) | 9.98 ms | 7.67 ms | 14.15 ms | 14.18 ms | **15.02 ms** | 17.59 ms |

\*Pre-fix masked stationary hits under `state="AEB"` at `v=0`.

## Key Code Changes Saved Locally

- `avsim/control/safety_gate.py` — `PedestrianPredictor`, `plan_safe_stop()`, and vectorized 8-zone `SurroundSafetyGate`.
- `avsim/control/decision.py` — 7-state `aeb_phase` (`IDLE | ARMED | WARNING | PARTIAL_BRAKING | FULL_AEB | HOLD | SAFE_RELEASE`), backward-compatible `aeb_state` (`IDLE | ACTIVE | HOLD`), `aeb_release_frames=3`, `aeb_release_margin_m=0.5`, swept-polyline `path_net_range`, invalid-LiDAR fail-safe (`0.0`), and monotonic TTC thresholds (`fcw=3.2 s`, `partial=2.6 s`, `full=0.9 s`).
- `avsim/control/crossing.py` — fast perpendicular cross-traffic vehicle detection (`|centre_y| < 25 m`, speed up to `16 m/s`).
- `avsim/server/threejs_bridge.py` — integrated `safety_gate`, `safe_stop`, `ped_predictions`; `CROSSING_STANDOFF_EXTRA_M = 1.6` (`2.0 m` soft crosswalk standoff decoupled from `0.4 m` physical bumper imminent AEB); fixed `set_kmh` lower clamp `10 -> 0.0`.
- `web/src/three/lidarBrake.ts` & `web/src/three/main.ts` — 5-frame latch/release, `isValidScan()` fail-safe, stale-LiDAR fail-safe (`> 0.25 s`).
- `tests/test_safety_gate.py` (9 tests) & `tests/test_aeb_fixes.py` (12 tests).

## Verification Summary

- Full non-GPU/non-sim pytest suite: `242/242` executed checks passed (1 skipped: `models/best.pt`, 26 deselected).
- Live YOLO26s WebSocket pipeline (`tests/test_threejs_pipeline.py`): `10/10` passed (`CPU FP32`, RTX 5050 `sm_120` lacks kernels in `torch 2.7.1+cu118`).
- Frontend (`web/`): `npm run typecheck` and `npm run build` passed (`5.06s`, 0 errors).

## Remaining Notes

- Total collisions are `20` (target `< 20` not yet reached): `19` stationary pedestrian side/corner hits + `1` rear-right quarter vehicle hit (`seed 120`, `ax=-1.21, ay=-1.75 m`, AEB fired immediately at `114.35 s`).
- Live browser WebGL checks (brake-light pixels, live keyboard `aebHold`/`veh.emergency`, `/three.html` disconnect) were not executed in Chromium.
- RTX 5050 GPU acceleration requires upgrading `.venv` PyTorch index from `pytorch-cu118` to `pytorch-cu128` (keeping `auto_device()` CPU fallback).
