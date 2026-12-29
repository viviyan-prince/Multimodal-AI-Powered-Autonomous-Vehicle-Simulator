# Reliability continuation (29 December 2026)

Reviewed WORK_DONE_SUMMARY.md and current source, tests and benchmark artifacts on autopilot-phase1. Preserved existing local HUD, camera, indicator, authentication and styling edits.

## Implemented

- Current LiDAR surround clearance now influences route lane changes and turn entry. The narrower gate checks immediate vehicle-body clearance, retains existing traffic-gap/right-of-way checks, and holds a committed change if close LiDAR returns block it.
- Route arbitration transforms the previous fused scene into the current ego frame, including ego motion and bounded object extrapolation.
- Stable pedestrian trajectory prediction supplies an additional reachable stopping constraint for a predicted crossing that overlaps driving time or a planned stationary vehicle footprint. Unconfirmed camera detections are excluded.
- Stop constraints are classified as FOLLOW, preventing accelerator override during constrained driving. Accelerator override respects the planner target and gear requests require a fresh perception result.
- Browser lidar release counts distinct scans, validates all 720 ranges, and resets sensor history at simulator restarts. AI transport maintains one outstanding packet and reconnects if an inference request stalls.
- Added safety gate, pose transformation, predictive stopping, invalid packet and single-flight regressions, plus the local live browser safety test script.

## Results

| 220 scenarios, identical seed set | Previous summary | Broad gate (rejected) | Current narrow gate + prediction |
|---|---:|---:|---:|
| Total contacts | 20 | 23 | 22 |
| Contacts while ego moving | 1 | 1 | 0 |
| Vehicle contacts | 1 | 1 | 0 |
| Missed AEB while moving | 0 | 1 | 0 |
| False AEB episodes | 42 | 38 | 48 |
| Route completion | 85.45% | 81.82% | 84.55% |

The current variant eliminates moving contacts and vehicle contacts in this benchmark. All 22 remaining contacts are pedestrians reaching the nearly stationary ego vehicle. Total contacts and route completion regress slightly versus the previous saved result. The current safety tradeoff prioritizes eliminating moving impacts; these results do not establish 100% reliability. The 42-route focused broad-gate-plus-prediction experiment had 13 contacts versus 20 previously, with no newly colliding seed in that subset. It was not the final build.

- 247 non-simulator, non-legacy, non-GPU pytest checks passed (27 deselected).
- Browser production build passed. Node tests passed for forward/reverse stopping, full accelerator, adjacent obstacles, invalid scans, delayed/reordered replies and packet backpressure.
- Live Chromium against local isolated auth-off test server: manual emergency brake held at 0 km/h with pedal pressed; fresh pedal press released. Autopilot did not engage within the live test timeout during the concurrent benchmark, so live stale-link recovery and brake-light pixels are still unverified. Normal driver authentication configuration was not changed.
- RTX 5050 cu128 wheel resolution failed due to DNS access to download.pytorch.org. Existing CPU fallback and package lock unchanged.

Full results are saved locally in reports/reliability_surround_narrow_220.json and reports/reliability_surround_broad_220.json. Existing benchmark and scoring remain unchanged.

## Reproduction

Use the normal simulator startup. The optional live test script scripts/threejs_live_safety_test.py requires a separate local server started with AVSIM_PETALEDGE_AUTH=off for isolated simulator physics testing. Do not set this in normal startup. The tests are virtual simulation only, not real vehicle validation.

