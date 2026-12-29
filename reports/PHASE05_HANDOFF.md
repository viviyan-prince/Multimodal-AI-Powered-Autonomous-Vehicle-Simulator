# Autopilot Upgrade Handoff — End of Phase 0.5

- **Date:** 2026-12-29
- **Branch:** `av-simulator-final` (base commit `d4d87be`)
- **Status:** Phase 0 and Phase 0.5 complete. **Zero driving code modified** (`avsim/control/*`, `avsim/fusion/*`, `avsim/server/threejs_bridge.py` are untouched).
- **Disclaimer:** All evaluations and physics in `avsim/eval/scenario_suite.py` are virtual simulation only.

---

## Files Added / Modified
- `avsim/eval/threejs_v2_map.json` — Exported v2 static city HD map from `web/src/three/city/network.ts` (`72` segments, `118` lanes, `74` junctions, `446` connectors).
- `avsim/eval/scenario_suite.py` — Deterministic 220-seed closed-loop suite reusing `summarize` from `scripts/threejs_autopilot_eval.py`, running the unaltered `ThreeJsAISession` stack with synthetic 720-ray LiDAR, camera detections (using `avsim.perception.class_map.category_of`), and painted signal lamp pixels read by `classify_signal`.
- `avsim/eval/phase05_diag.py` — Diagnostic script producing control-suite, `STOP_HOLD`, false-AEB source, signal confusion, 3 s pre-collision traces, tick-by-tick logs, and moving-tick-only metrics.
- `tests/test_scenario_suite.py` — Coverage, determinism, swept-path GT scoring, pedestrian movement, parked-car clearance, and detection `category` regression tests.
- Reports written:
  - `reports/phase0_baseline.json` (original Phase 0 run)
  - `reports/phase05_control.json` (empty-road, all-green control run)
  - `reports/phase05_diagnostics.json` (full Phase 0.5 diagnostics)
  - `reports/phase05_tick_logs.json` (tick logs for seeds `2, 60, 66, 78, 93, 136, 137, 149, 159`)
  - `reports/phase05_baseline.json` (clean 220-seed baseline after harness-only fixes)
- Note: `reports/test_baseline_10hz.json` and `reports/test_baseline_25hz.json` were updated by `pytest`.

---

## Harness-Only Bugs Fixed in Phase 0.5
1. **Pedestrian freeze/vibration (`WorldSim.step`):** Clamping `walk_phase` to `hi - 0.05` and then adding `v * dt` (`~0.05–0.07`) trapped pedestrians vibrating ±6 cm inside/beside the lane forever (caused `519,355` `STOP_HOLD` ticks and `15,825/15,873` false AEB ticks). Fixed with clean modulo reflection inside `[lo, hi]`.
2. **Missing detection `"category"` (`synthesize_sensors`):** Detections lacked `"category"`, so `SceneFusion` treated every camera object as `UNCLASSIFIED`. Fixed using `avsim.perception.class_map.category_of`.
3. **Parked-car junction clearance & blind traffic (`WorldSim`):** Kept parked cars `>= 22 m` from junction centres, widened background traffic's forward ego check (`(a.width + EGO_WIDTH) * 0.65`, `36 m`), and avoided teleporting traffic within `40 m` of ego at lane ends.
4. **Moving-tick metrics & missed-AEB split:** Added moving-tick-only (`v > 0.3 m/s`) jerk and lateral error reporting alongside all-tick values, and split `missed_aeb_episodes` into `moving_fwd` vs `stopped_hit` without loosening the total count.

---

## Baseline Results (Seeds `0..219`, 72/72 Segments, All 5 Junction Types & Directions)

**Control suite (empty road, all signals green):** `219/220` completed, `0` AEB ticks (`158.5 s`). Only failure: `seed 116` (roundabout loop driving bug, see below).

**Signal classification (`59,745` samples, `sig_d < 85 m`):** `100.0%` raw colour accuracy when active (`0` misreads, `0` unsafe greens). `8.9%` inactive (outside horizon), `0.9%` conservative 3-of-4 green confirmation lag.

| Metric | Old Phase 0 (`phase0_baseline.json`) | New Phase 0.5 (`phase05_baseline.json`) | Target |
|---|---:|---:|---|
| Runtime / Distance | `897.03 s` / `40.02 km` | `256.77 s` / `89.03 km` | — |
| Route completion (avg progress) | `8.64%` (`39.04%`) | `77.73%` (`171/220`, `86.96%`) | `>= 99%` |
| Collisions caused by ego (total) | `2` (`12`) | `42` (`42`) | `0` |
| Missed AEB episodes (ticks) | `9` (`9`) | `9` (`9`) `[moving_fwd=6, stopped_hit=3]` | `0` |
| False AEB episodes (ticks) | `10,116` (`15,873`) | `84` (`422`) | `0` |
| Stuck > 30 s without valid reason | `24` | `2` *(seeds `38`, `192`)* | `0` |
| `STOP_HOLD` ticks | `867,307` | `58,583` | — |
| Jerk <= 2.5 m/s^3 (all / moving, excl. AEB) | `97.04%` / `79.15%` | `85.03%` / `82.66%` *(moving max `60.859`)* | `>= 95%` |
| Mean / p95 lateral error (all / moving) | `0.104` (`0.113`) / `1.109 m` | `0.120` (`0.124`) / `1.272` (`1.291`) m | `<= 0.25 m` mean |
| Steering reversals (total / per km) | `476` (`11.9/km`) | `932` (`10.5/km`) | track |
| Headless control-loop p95 latency | `9.75 ms` *(excl. YOLO)* | `9.98 ms` *(excl. YOLO)* | `<= 150 ms` GPU |
| Red-light violations | `0` | `0` | `0` |

**Phase 0.5 collision breakdown (`42` total):** `37` `pedestrian:person`, `3` `vehicle:car`, `1` `vehicle:bus`, `1` `vehicle:truck` (`7` non-collision incomplete runs).
**Worst false-AEB seeds (Phase 0.5):** `158` (`6` ep / `75` ticks), `40` (`3`/`37`), `200` (`3`/`31`), `141` (`3`/`28`), `151` (`4`/`27`), `130` (`2`/`20`).

---

## Verified Driving Bugs to Address in Phases 1–4
- **Phase 1 (AEB):** `84` false AEB episodes (`422` ticks); `path_net_range` single-arc approximation and no AEB hysteresis (e.g., `seed 93` flickering `CRUISE <-> FOLLOW <-> AEB` on an off-corridor pedestrian at `ey=-1.77 m`; `seed 78` at `ey=1.94 m`; `seed 23` false brake 38/60 ticks pre-collision). Filter static off-road LiDAR structure without hiding unknown returns inside the swept footprint. Check noisy tracker closing speed on new/re-associated tracks. Log every AEB with source/object/range/closing speed/frame.
- **Phase 1 pre-check:** Inspect a sample of the `37` `pedestrian:person` collisions in `reports/phase05_baseline.json` (front vs side/blind-crossing) before tuning AEB so pedestrian harness behavior vs real forward-AEB misses are separated cleanly.
- **Phase 2 (360° safety gate):** `seed 136` (blind side/rear truck impact mid-turn) and `seed 149` (side car impact at `ex=0.21, ey=-1.84` mid-turn). Create `avsim/control/safety_gate.py`.
- **Phase 3 (Smooth cruising & tracking):** Moving non-AEB jerk is `82.66% <= 2.5 m/s^3` (max `60.859 m/s^3`); p95 lateral error `1.291 m`; `seed 116` loops endlessly on Lotus Circle roundabout `J0_320:NS0+1>EW320+b1` (`nav_r_116_1`, `s=88.1`, `off=-1.0`, `v=5.72 m/s`); wide turn offset `1.37–1.42 m` on `seeds 136, 149`.
- **Phase 4 (Recovery / stuck):** Investigate stuck seeds `38` and `192`.

---

## Verification & Run Commands
- **Unit & leak tests (last run before handoff: `6 passed in 28.72s`):**
  ```powershell
  .venv\Scripts\python -m pytest tests\test_scenario_suite.py tests\test_no_ground_truth_leak.py -q
  ```
- **Full pytest (last run end of Phase 0: `207 passed, 16 skipped in 216.98s`; 16 legacy MetaDrive tests skip because `models/best.pt` is not installed):**
  ```powershell
  .venv\Scripts\python -m pytest -q
  ```
- **220-seed baseline suite (~4.3 min on 8 workers):**
  ```powershell
  .venv\Scripts\python -m avsim.eval.scenario_suite --runs 220 --workers 8 --out reports\phase05_baseline.json
  ```

## Next Step
Start **Phase 1: Accurate emergency braking** strictly one phase at a time, writing failing tests first, keeping `tests/test_no_ground_truth_leak.py` green, and comparing every phase against `reports/phase05_baseline.json`.
