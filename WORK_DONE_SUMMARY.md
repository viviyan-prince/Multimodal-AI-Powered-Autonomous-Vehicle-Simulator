# Work Done Summary (`autopilot-phase1`)

**Date:** 2026-12-29  
**Branch:** `autopilot-phase1` (base commit `d8cbd6f`)  
**Git status:** All changes are **saved locally on your laptop** (not committed and not pushed to GitHub).  
**Disclaimer:** Virtual autonomous-vehicle simulator only; parameters and test results are simulation-only and not validated for real vehicles.

---

## 1. Complete Emergency-Braking Audit (Read-Only)
- Traced the entire emergency-braking pipeline from sensors (`720-ray LiDAR`, `60° HFOV camera -> YOLO26s + ByteTrack`, `SceneFusion`) through control (`LidarBrake`, `CrossingMonitor`, `DecisionEngine`, `SafetySupervisor`, `_rear_check`, `rearBrakeLocal`, `veh.emergency`, `guardKerb`) to physics (`EgoDynamics.integrate`, max `9.0 m/s^2`) and brake lights (`car.tail.color`).
- Answered all 14 audit questions with exact file/function/threshold citations and analyzed the 9 historical missed-AEB seeds in `reports/phase05_baseline.json`.

## 2. Functional Verification (Before Code Changes)
- Ran existing `pytest` suite (`221/221` active checks passed after redirecting `YOLO_CONFIG_DIR` out of restricted AppData), frontend `typecheck` + `vite build`, and standalone browser/backend scenarios **A–O**.
- Measured browser `LidarBrake` stopping distances (`10–60 km/h`, `-5 / -10 km/h`).
- Discovered and confirmed key bugs:
  1. No AEB latch/hold/safe-release hysteresis (single-frame dropout released immediately on both backend and browser `LidarBrake`).
  2. `path_net_range()` approximated the planned path as a single circular arc (`~15 m` chord), causing false AEB on off-path walls beyond turns.
  3. Browser `LidarBrake` silently returned `false` on `NaN`, `Infinity`, and empty LiDAR arrays.
  4. `stopping_distance` mathematically shadowed TTC `partial` (`1.5 s`) and `full` (`0.9 s`) stages for all `TTC <= 2.081 s`.
  5. `threejs_bridge.py` clamped `set_kmh = 0.0` up to `10.0 km/h`.
  6. `DecisionEngine` fired `state="AEB"` even when already stopped at `0.0 m/s`, masking stationary side hits and inflating false AEB episodes (`172`).
- Reran the 220-drive benchmark on the pre-fix working tree (`20` collisions, `19` ped, `1` veh, `172` false AEB episodes / `439` ticks, `0` moving-forward missed AEB, `85.45%` route completion).

## 3. Core Emergency-Braking Fixes (TDD)
- Added failing regression tests first in [test_aeb_fixes.py](tests/test_aeb_fixes.py), confirmed red (`10 failed, 1 passed`), then implemented:
  1. **AEB latch, `HOLD`, and safe-release:**
     - Backend ([decision.py](avsim/control/decision.py)): `aeb_state` (`IDLE | ACTIVE | HOLD`), `aeb_release_frames = 3`, `aeb_release_margin_m = 0.5`, `aeb_hold_brake_cmd = -0.6`. Holds full brake through transient dropouts; switches to firm brake-hold (`-0.6`, `STOP_HOLD`) at standstill (`v < 0.15 m/s`).
     - Browser ([lidarBrake.ts](web/src/three/lidarBrake.ts)): `clearFramesRequired = 5` consecutive valid clear scans before release.
  2. **Full swept planned-path corridor:** Replaced single-arc `path_net_range()` with vectorized full-polyline projection clamped strictly to `[0, L]` per segment (ignoring `s <= 0` behind ego and off-path walls past turns).
  3. **Invalid & stale LiDAR fail-safes:**
     - Backend `path_net_range()` returns `0.0` and `DecisionEngine` fires `aeb_source="lidar_invalid"` (`-1.0`) on empty/`NaN`/`Inf`/out-of-range scans.
     - Browser `LidarBrake` adds `isValidScan()` (`invalidScan = true`, returns `true`, resets `clearFrames = 0`).
     - Browser [main.ts](web/src/three/main.ts) adds stale-LiDAR guard (`simT - scanTime > 0.25 -> throttleBrake = -1`).
  4. **Reconciled monotonic TTC stages:** `fcw_ttc_s = 3.2 s`, `partial_brake_ttc_s = 2.6 s`, `full_brake_ttc_s = 0.9 s` (preserving `BaselineController.stopping_distance` and `test_side_lane.py`).
  5. **Zero target-speed fix:** Fixed both lower clips in [threejs_bridge.py](avsim/server/threejs_bridge.py) from `10` to `0.0`.
  6. **Tested and reverted `blocking = 5.5`:** Widening `CrossingMonitor` `blocking` from `3.6` to `5.5` caused more stopped side hits (`25` collisions), so it was reverted back to `3.6`.

## 4. Trajectory Investigation, Parameter Sweep & Fast Cross-Traffic Fix
- Traced seeds `18, 62, 115, 140` (stationary pedestrian side/corner hits) and `seed 34` (the lone vehicle collision: perpendicular crossing car at `9.49 m/s`).
- Ran a controlled 12-config isolated sweep on the 77 active seeds (`partial_brake_ttc_s`: `1.5–2.6`, `aeb_release_frames`: `3/5`, `aeb_release_margin_m`: `0.5/1.0/2.0`):
  - Lowering `partial_brake_ttc_s` below `2.6` introduced a moving-forward missed AEB (`mf=1` on `seed 116`) — rejected.
  - Keeping `partial_brake_ttc_s = 2.6` with `aeb_release_frames = 3` and `aeb_release_margin_m = 0.5` kept `mf = 0` while cutting false AEB episodes.
  - Tested `+ behind` skip rule in `CrossingMonitor` — introduced `mf=1`, rejected.
- Added fast perpendicular cross-traffic vehicle detection in [crossing.py](avsim/control/crossing.py) (`|centre_y| < 25 m`, speed up to `16 m/s`, `|lateral| > 2.5 m && toward > 4.0 m/s && s < 16 m`).
  - Added TDD test `test_crossing_monitor_detects_fast_perpendicular_vehicle` (red -> green).
  - Full 220-drive result: `22` collisions (`22` ped, **`0` vehicle** — fixed `34` & `213`), `48` false AEB (`119t`), `mf=0`, `84.55%` completion, `7.10 ms` p95 latency.

## 5. Predictive Pedestrian Safety, 360° Safety Gate & 7-State AEB
- Classified all 22 remaining collisions (`reports/aeb_diag_22_collisions.json`): `21/22` at `ev = 0.00 m/s`, `17/22` under `yield_crossing`, `13/22` right-side (`side-R`).
- Built [safety_gate.py](avsim/control/safety_gate.py) (vectorized, no ground truth):
  - `PedestrianPredictor`: temporal tracking, acceleration smoothing, confidence/freshness/track age, growing uncertainty radius, occlusion persistence (`0.6 s`), motion classes, and `t_enter`/`t_leave`/`t_intersect` on the swept path.
  - `plan_safe_stop()`: selects reachable safe stopping standoff before active crossings, or flags `mrm_no_safe_stop`.
  - `SurroundSafetyGate`: 8-zone (`FRONT`, `FRONT_LEFT`, `FRONT_RIGHT`, `LEFT`, `RIGHT`, `REAR_LEFT`, `REAR_RIGHT`, `REAR`) occupancy model with explicit `OCCLUDED` / `STALE` states and maneuver gating (`ALLOW | WAIT | ABORT`).
- Upgraded [decision.py](avsim/control/decision.py) with explicit 7-state `aeb_phase` (`IDLE | ARMED | WARNING | PARTIAL_BRAKING | FULL_AEB | HOLD | SAFE_RELEASE`) while preserving `aeb_state`.
- Integrated `safety_gate`, `safe_stop`, and `ped_predictions` into [threejs_bridge.py](avsim/server/threejs_bridge.py) WebSocket replies.
- Added 9 tests in [test_safety_gate.py](tests/test_safety_gate.py) covering L->R/R->L crossings, two simultaneous pedestrians, occlusion retention, stationary roadside non-conflict, safe-stop planner, 360° zones + invalid/stale LiDAR, 7-state `aeb_phase`, and decoupled crosswalk standoff.

## 6. Decoupled Crosswalk Standoff Planning (`CROSSING_STANDOFF_EXTRA_M = 1.6`)
- Decoupled soft crosswalk standoff planning (`0.4 m` physical + `CROSSING_STANDOFF_EXTRA_M`) from the physical `0.4 m` imminent AEB trigger in [threejs_bridge.py](avsim/server/threejs_bridge.py).
- Swept **all 220 drives** across four values (`0.0, 1.2, 1.6, 2.1 m`):
  - **`extra = 1.6 m` (`2.0 m` total standoff) won across the full 220 drives:**
    - Total collisions: **`20`** (fixed `14, 18, 30, 62, 115, 140, 152`; down from `42` Phase 0.5 / `22` prior baseline).
    - Pedestrian collisions: **`19`** (-49% vs Phase 0.5 `37`).
    - Vehicle collisions: `1` (`seed 120`, right-rear quarter hit `ax=-1.21, ay=-1.75 m`; AEB fired immediately at `114.35 s`).
    - Moving-forward missed AEB: **`0 / 220`**.
    - False AEB episodes (ticks): **`42 (106t)`** (-76% vs pre-fix `172`, -13% vs `48`).
    - Route completion (avg progress): **`85.45%` (`91.61%`)**, `94.12 km` simulated.
    - Mean lateral error: **`0.047 m`** (moving `0.049 m`); jerk <= 2.5 m/s^3: **`85.77%`** (`82.37%` moving); steering reversals: **`10.0/km`**.
    - Headless control-loop p95 latency (YOLO excl.): **`15.02 ms`** (budget `150 ms`).

## 7. Hardware & CUDA Check (RTX 5050 Laptop GPU)
- GPU: `NVIDIA GeForce RTX 5050 Laptop GPU`, driver `621.24`, `8151 MiB`, Compute Capability **`12.0` (`sm_120`, Blackwell)**.
- `.venv` currently installs `torch 2.7.1+cu118` / `torchvision 0.22.1+cu118` (supports `sm_37`..`sm_90`, no `sm_120`).
- `auto_device()` cleanly falls back to `CPU FP32` (`~49–54 ms` idle inference; `59.7–93.7 ms` under 16-worker contention).
- Upgrade path: switch `pyproject.toml` PyTorch index from `pytorch-cu118` to `pytorch-cu128` and reinstall with network access.

## 8. Final Verification Counts
- Full non-GPU/non-sim `pytest` suite (`241` passed in full run + `9/9` `test_safety_gate.py` after updating stale `11.0 -> 10.4` input for `1.6 m` standoff): **`242/242` active checks passed** (`1` skipped: `models/best.pt`, `26` deselected).
- Live YOLO26s WebSocket pipeline (`tests/test_threejs_pipeline.py`): **`10/10` passed** (`CPU FP32`).
- Ground-truth leak check (`tests/test_no_ground_truth_leak.py`): **`2/2` passed**.
- Frontend (`web/`): `npm run typecheck` and `npm run build` passed (`5.06s`, 0 errors; built into `web/dist`).

## 9. Saved Files Reference
- **Code:** `avsim/control/safety_gate.py`, `avsim/control/decision.py`, `avsim/control/crossing.py`, `avsim/server/threejs_bridge.py`, `web/src/three/lidarBrake.ts`, `web/src/three/main.ts` (+ built `web/dist`).
- **Tests:** `tests/test_safety_gate.py`, `tests/test_aeb_fixes.py`.
- **Reports & Benchmarks:**
  - `reports/AEB_ENGINEERING_REPORT.md`
  - `reports/aeb_benchmark_220_final.json` (`extra=1.6 m`)
  - `reports/aeb_benchmark_220_prefix.json`
  - `reports/aeb_benchmark_220_standoff_0.0.json`
  - `reports/aeb_benchmark_220_standoff_1.2.json`
  - `reports/aeb_benchmark_220_standoff_2.1.json`
  - `reports/aeb_diag_22_collisions.json`
  - `reports/aeb_param_sweep_77.json`
- **This summary:** `WORK_DONE_SUMMARY.md`

## 10. Earlier Local Work Also Present on `autopilot-phase1`
Uncommitted local work already in the working tree from prior sessions remains intact: top-left HUD cleanup (`web/src/three/hud.tsx`), dual-mode 360° camera (`web/src/three/cameraControllers.ts`), automatic turn indicators (`web/src/three/turnIndicator.ts`, `web/src/three/petalCar.ts`), left-turn checks (`tests/test_left_turn_clearance.py`, `reports/LEFT_TURN_CHECKS.md`), plus your edit in `face_voice_kit/face_scan.css`.

## 11. Open Items / Not Tested
- Total collisions are `20` (target `< 20` not yet reached): `19` stationary pedestrian side/corner hits + `1` rear-right vehicle hit (`seed 120`).
- Live Chromium WebGL checks (brake-light pixels, live keyboard `aebHold`/`veh.emergency` release, live `/three.html` disconnect recovery) were not executed.
- `SurroundSafetyGate.check_maneuver()` is exposed in WebSocket replies and unit-tested, ready to be wired directly into `RouteFollower` lane-change/turn arbitration.
- Upgrading `.venv` PyTorch to `cu128` for native RTX 5050 GPU inference remains pending.

## 12. Follow-up reliability work (29 December 2026)

Implemented immediate surround clearance gating for route maneuvers, ego-motion compensation for previous fused scene, predictive pedestrian stopping, browser distinct-scan emergency latch/reset, single-in-flight AI transport and accelerator/gear interlocks. Preserved other local edits. The full benchmark now has zero moving contacts and zero vehicle contacts, with 22 stationary pedestrian contacts, 48 false AEB episodes and 84.55% route completion. The prior 20-contact baseline remains preserved. 247 active tests and frontend build passed. Live manual emergency hold/release passed; live autopilot engagement timed out under concurrent workload. CUDA upgrade blocked by DNS. See reports/RELIABILITY_CONTINUATION.md for exact results and limitations. All work is local, with no commit or push.

## 13. Manual AEB, keyboard takeover and roundabout recovery (29 December 2026)

- Any keyboard keydown now disengages autopilot immediately, including Up arrow/W; Tab does not re-engage in the same key event. Typing in navigation fields does not issue driving commands. No inherited autopilot throttle on takeover.
- Manual AEB is based on the current 360-degree raw LiDAR swept footprint, not on a previous autopilot decision or broad camera TTC. Target clearance at standstill is 0.30 m, with speed/acceleration/actuator compensation while moving. Steering target and odometry compensation for the latest scan are used. Five distinct clear scans release the brake; explicit driver emergency stop remains separately latched. Fresh independently predicted crossing hazards still brake when stopping distance requires it.
- Backend manual AEB reports the physical corridor, and manual HUD filters stale remote AEB requests. Browser braking remains independent of camera/WebSocket availability.
- Roundabouts: the backend ROI now includes the actual circulating annulus and approach strips, excluding the island; cruise selects terminal connectors before the road ends; localisation resumes a directed connector on re-engagement or cold start, including where straight-lane localisation fails. Committed junction trajectories survive route updates. Exit transition checks heading and connector progress, and circulating traffic uses the ring-specific yield check.
- Lane recovery adds a bounded second-layer curvature-constrained escape search if the greedy/merge/junction alternatives fail, then re-plans after the first safe arc. Kerb guard can align the wheels at standstill before attempting clearance. A truly boxed-in car still holds safely.
- Validation: 63 recovery tests passed; 40 focused braking, pipeline and roundabout/left-turn tests passed (excluding live YOLO and exhaustive city-left sweep); an additional cold-start roundabout bridge regression passed. All 30 ring connectors tested at 3 mid-path points, six left/straight/right departures tested using actual browser vehicle physics, and static obstacle stopping runs at 5–50 km/h / reverse / full acceleration yielded 0.38–0.59 m clearance with no impacts. Stationary 29 cm/31 cm boundary, five distinct clear scans, and frontend production build passed. Full live browser traffic and keyboard interaction were not re-tested in this pass; universal collision-free operation is not established. No commit or push.

## 14. Signal recognition and invisible roundabout kerbs (29 December 2026)

- Identified an invisible roundabout collision defect: the former square island collider (half-extents 9.2 m) extended beyond the 11.5 m circular island at its corners, and collision road radius 20.0 m ended 0.6 m before the rendered outer pavement. Replaced the square with inscribed LiDAR/collision strips and shared the visible outer apron across frontend physics, rendering, and backend HD-map ROI. The circular island remains forbidden.
- Manual driving now uses the same predictive kerb stopping check as autopilot, reports a distinct kerb-protection warning, permits steering at standstill and reverse escape, and only rotates wheels following successful physics movement. Key releases are captured even when navigation inputs intercept events. Added diagnostic fields for steering, throttle, manual kerb protection and AEB.
- Signal votes now retain the stable world-space signal-head identity across route rebuilds. Added calibrated pixel recognition of the three actual visible lamp locations, including when YOLO misses the head. Uses the synchronous RGB camera frame and only same-frame YOLO boxes, rejects ambiguous/dark crops and cross-street mismatches, and still requires three green votes. Red/amber at a stationary stop line holds the vehicle; a green vote alone cannot commit a stationary vehicle to crossing. No simulator live signal state is passed to the planner.
- WebSocket reconnect no longer carries an old error after a valid response; slow-packet reconnect timeout is 5 seconds while the existing short stale-control fail-safe remains active.
- Verification: 42 focused tests passed, 11 deselected (including real YOLO and exhaustive left-turn run). Includes JPEG signal recognition at 18/35/60 m, route-rebuild green voting, red-at-line hold, dark/green-background rejection, roundabout diagonal inner/outer clearance, manual guarded stop and reverse escape, and existing braking/bridge/roundabout regressions. Frontend production build passed. Live rendering and traffic replay were not performed; no local backend listener was observed on port 8091 during inspection. Restart the backend and refresh Three.js before testing. No Git commit or push.
 
## 15. Graduated manual braking, crossing traffic and Lotus Circle entry (29 December 2026)

- Read the existing work summary and preserved the user's uncommitted changes. Automatic keyboard takeover now checks only ArrowUp/Down/Left/Right; camera, indicators, horn, speed controls and unrelated keys do not disengage autopilot. Tab engages only; explicit manual/ignition/restart and safety transitions retain their semantics.
- Local LiDAR assistance separates a comfort speed cap from a full emergency intervention. It measures swept vehicle-body clearance using the actual commanded steering, compensates scan pose for ego motion, estimates compact moving returns across distinct 20 Hz scans and predicts crossing motion between camera replies. Stationary threshold is 0.30 m; moving vehicles need a speed-dependent physical stopping envelope rather than waiting until 30 cm. Invalid scan protective stopping and five-distinct-clear-scan release remain. Distant hazards now use the separate slowdown state; manual HUD/logs do not present unexecuted backend AEB predictions as applied emergency braking.
- Backend three.js decision uses a physical braking envelope and requires raw swept-path LiDAR evidence for camera/TTC full AEB. Camera-only conflict can still initiate partial braking. Follow the actual ego-to-planned-lane approach rather than an immediately offset lane projection. Current raw crossing prediction is exposed to manual control, gated by capture age/steering and odometry.
- Roundabout yielding excludes mapped static island returns from fusion only (raw collision protection retained), separates upstream circulating motion from downstream traffic and queued approach vehicles, and checks the actual clockwise merge. NPC traffic no longer uses a blanket roundabout-box hold, checks its own full footprint along connectors at 0.5 m intervals and forecasts the player's movement, and uses signed oncoming velocity in lane-following. This changes simulated NPC behaviour, not the ego AI's sensor inputs.
- Verification: 44 focused tests passed (11 deselected, including real YOLO and exhaustive city-left sweep), then 2 additional focused regressions passed for camera-only TTC and island ROI. Browser-physics regressions include manually accelerating towards a static obstacle, a 6 m/s perpendicular motorcycle, 29/31 cm stationary clearance, adjacent-lane safety, NPC footprint prediction and valid/invalid scan handling. Roundabout-yield regression checks island, approach queue, approaching/clearing circulating traffic and stationary merge obstruction. TypeScript type checking and production build passed (existing large-bundle warning). Live full-city browser traffic and real YOLO replay not verified; no backend listener observed at port 8091. Restart backend and refresh the client before testing. No commit or push; no claim of universal collision-free operation.
 
## 16. False stops, adjacent traffic AEB and accurate roundabout tracking (29 December 2026)

- Reproduced the reported adjacent-traffic false AEB in the actual TypeScript LiDAR + vehicle dynamics test: an oncoming car one lane away passed the ego and the changing visible face was mistaken for an inward-moving car. Track estimates now require a second time baseline and coherent translation of both world-coordinate support edges before extrapolating motion. The oncoming pass and perpendicular motorcycle collision-avoidance regressions both pass.
- Fixed the motorcycle-at-12.1 m STOP_HOLD case: motorcycles follow vehicle ACC spacing rather than the pedestrian stop gap; Three.js normal following gap is 4.2 m from ego origin (about 2.1 m bumper clearance), pedestrian gap 5.5 m. A confirmed in-path pedestrian and actual crossing risk retain protection. Distant adjacent pedestrians do not cap speed or show "Pedestrian ahead"; unmatched camera detections cannot override the planned corridor.
- Current LiDAR is not fused against stale image boxes. Objects use actual finite-path measured surface points (not a cluster centroid or opposite lateral signs across different legs of a curve). In-path camera-only estimates require nearby raw LiDAR support in the same swept corridor. Simulator AEB uses ego speed for the physical stopping envelope rather than noisy relative-speed estimates; raw and predictive crossing channels retain independent protection. The supervisor clears discontinued AEB immediately and uses the actual simulator stopping distance.
- Roundabout route tracking uses local lookahead for all ring connectors, smooth taper from ego to route, metre-spaced path samples, smoothed physical curvature and a distance-aware approach speed profile. Kerb protection first tries reduced acceleration before full braking. All 30 roundabout connectors now pass closed-loop browser physics from a 0.42 m initial lateral offset with a 105 km/h setpoint (test environment, not overriding mapped road speed limits in the simulator).
- Signal pixel recognition tolerates JPEG / tone-mapped colour desaturation and intermittent valid frames. Three green votes are still required, including a recent green; red/amber invalidates earlier green votes. Confirmed static signal-head projection visibility at the stopped pose for all 53 approach lanes. Unknown/red still require stopping; no simulator traffic-light phase is injected.
- Validation: 86 tests passed, 1 deselected (exhaustive 216-city-left-turn sweep). Includes real local YOLO WebSocket inference, all 30 roundabout connector closed-loop test, 53 signal approach visibility checks, synthetic JPEG signal recognition, manual AEB, adjacent oncoming traffic and crossing traffic. TypeScript typecheck and production build passed (large chunk warning). Full live city replay not performed. Saved all changes locally, no commit or push. Restart backend and refresh simulator before retesting.

## 17. AAA Photorealism, Weather, Audio & Performance Pass (`visual-realism-v3`, 29 December 2026)

**Branch:** `visual-realism-v3` (branched from `backup/wip`, base Hero Street v1 commit `341ee38`).  
**Git status:** Committed locally on `visual-realism-v3` (**not pushed to GitHub**; `models/petaledge/face.pxe` never committed). Pre-existing concurrent safety diffs in `avsim/fusion/{scene,tracking}.py`, `avsim/server/threejs_bridge.py`, `tests/{test_aeb_fixes,test_side_lane,test_threejs_pipeline}.py`, `tests/three_braking.ts`, and `reports/test_baseline_*.json` were left intact and **not** mixed into this commit.

### Implemented Changes
- **Environment & Hero Street (`web/src/three/heroStreet.ts`, `web/src/three/kit.ts`, `web/src/three/daynight.ts`, `web/src/three/atmosphere.ts`):**
  - Dual-blended Poly Haven CC0 2K PBR asphalt (`asphalt_02` + `asphalt_04`), concrete pavers, plaster walls, faded chipped markings, hairline cracks, potholes, oil stains, feathered irregular bitumen repair patches (replaced sharp rectangular edges), black-yellow kerbs flush at `|z| >= 7.50 m`, cast-iron drains, and kerbside sand drifts.
  - 2–5 storey buildings with inset windows, grilles, chhajjas, balconies, AC units, Sintex tanks, rolling shutters, awnings, muted stocked shop interiors, posters, electric poles/transformer drops, sagging catenary wires, tea stalls, produce carts, sculpted parked scooters, barricades, litter, and wind-swaying dusty olive neem trees (`WEATHER_TIME`).
  - Snapped the `MARINA AVE · BUS STOP 14` route board directly onto the procedural bus shelter back glass via `worldColliders`.
  - Softened night `windowMats` emissive glow (`0.72 -> 0.46`), `signMats` (`0.42 -> 0.36`), overhead `PointLight` wash (`38 -> 26`), and `poolMat` opacity (`0.28 -> 0.22`) for richer dark urban night contrast without bloom blowout.
  - Shared scooter geometries/materials (`makeScooterMats`) and cached blade-sign materials (`bladeMatCache`) for draw-call batching.
- **Dynamic Weather & Windshield (`web/src/three/weather.ts`, `web/src/three/kit.ts`):**
  - `clear | cloudy | rain` modes (`KeyY` or top-centre pill) driving shared uniforms `WEATHER_TIME` and `WEATHER_WETNESS` (darkening + smooth puddle roughness reflections on asphalt).
  - Slanted falling rain streaks (`2200` on High/Ultra), tyre spray / dry dust plumes, and drifting clouds.
  - Functional windshield wipers (`order: "ZYX"`, rake `+0.95 rad`) and crisp refractive droplet/streak film (`rake: -0.95 rad`, cleared wiper arc, zero fuzzy bokeh blobs) strictly on `EGO_LAYER` (never rendered by `AICamera` or mirrors).
- **Procedural Real-World Audio (`web/src/three/audio.ts`):**
  - Pure Web Audio API `SimAudio` (`KeyM` mute): RPM-synced engine w/ virtual 6-speed gearbox, tyre/road friction + wet hiss + corner/brake squeal, wind noise (~v²), city ambience + nearest-NPC pass-by swell, indicator tick-tock, and suspension thuds.
- **Cinematic Camera & Pedestrians (`web/src/three/cameraControllers.ts`, `web/src/three/peds.ts`, `web/src/three/main.ts`):**
  - Adjustable FOV (`window.__avsim.setFov`), damped longitudinal chase inertia from `ego.acc`, cinematic mode (`KeyU`) cleanly hiding `#leftcol`, `#rightcol`, `#hud`, `#overlay`, camera pill, and `.tod` time-of-day widget.
  - Pedestrian clothing tint variation cached across 6 shared material variants (`matCache`) plus zebra traffic checks (`< 16 m` ego distance pauses stepping off kerb).
- **Autopilot / Physics Integrity (`web/src/three/dynamics.ts`, `avsim/control/decision.py`):**
  - `guardKerb()` tests steering recovery toward `0` when `|v| > 4.0 && |steer| < 0.25` to prevent false kerb slams on slight straight-road nudges.
  - Tightened predictive left-turn speed reduction (`preview >= 28.0 m`, `1.8 m/s²` comfort decel, `10 m` entry buffer).
- **Performance Optimization (`web/src/three/atmosphere.ts`, `web/src/three/main.ts`, `web/src/three/cockpit.ts`, `web/src/three/sensors.ts`):**
  - Set `high` preset to true `1080p` (`pr: 1.0`), 2-cascade `CSM` (`1024²`, `maxFar: 105`), smart shadow-map invalidation (re-render on ego move `> 0.35 m`, heading `> 0.025 rad`, sun move, or every 2–3 frames), zero-MSAA alternating mirrors (`samples: 0`, `far: 140`).
  - Precomputed bounding-sphere broadphase in `Lidar.scan()` (bit-exact ray hits, ~10× faster than per-ray trig).
  - Throttled offline `aiTick` preview to `2 Hz` when `link === null` (`?ai=0`) while preserving full `20 Hz` when connected to the AI backend.
  - Ablation proved `UnrealBloomPass` + `SMAAPass` consumed ~23+ FPS on `high`. Switched `low`/`med` to direct hardware-AA rendering, `high` to **`4×` hardware MSAA HalfFloat RT + half-res bloom + `OutputPass`** (crisper thin wires and >2× FPS), keeping `GTAO` (`0.4×`) + `SMAA` on `ultra`.

### Verification & RTX 5050 Benchmarks (`1920x1080`, Edge D3D11)
- **WebGL renderer:** `ANGLE (NVIDIA, NVIDIA GeForce RTX 5050 Laptop GPU (0x00002DD8) Direct3D11 vs_5_0 ps_5_0, D3D11)`.
- **Build:** `npm --prefix web run build` (`tsc -b && vite build`) passed cleanly (`4.10s`, 0 errors).
- **Tests:** `pytest tests/test_no_ground_truth_leak.py tests/test_safety_gate.py tests/test_aeb_fixes.py tests/test_braking.py tests/test_left_turn_clearance.py tests/test_signal_reliability.py -k "not exhaustive" -q` → **`65 passed`** (`79.90s`). `tests/three_braking.ts` (via esbuild + Node) passed across `-10..50 km/h` and full acceleration (`0.38–0.59 m` clearances).
- **Visual captures:** Inspected `reports/visual/aaa_v3/` (`day_chase_cinematic.png`, `rain_chase_cinematic.png`, `rain_driver.png`, `night_chase.png`) and `aaa_v2/` (`day_facade.png`, `night_street_detail.png`, `day_ai.jpg`, `rain_ai.jpg`, `night_ai.jpg`) — `0` JS errors, `ai_errs: {}`.
- **VRAM (`aaa_v3` `high`):** **`3,090 / 8,151 MiB`** (well under 6 GB).
- **FPS comparison (`1920x1080`, `profile_presets.py` & `hero_shots.py`):**
  - `low`: `37.4–42.3` → **`56.1–57.1 FPS`** (ext) / `45.0–56.1` (int), `609–667` main draw calls.
  - `med`: `27.5–30.5` → **`39.3–40.3 FPS`** (int) / `32.5–39.3` (ext), `671` main draw calls.
  - `high`: `14.8–18.7` (`aaa_v1`) → **`36.4–39.0 FPS`** (`profile_presets.py`) / **`33.9–38.1 FPS`** (`hero_shots.py`, `> 2×` faster!), `756` main / `1,471–1,664` shadow-frame calls, `1.19M` main / `2.75M` shadow-frame tris.
  - `ultra`: `16.7–19.0` → **`20.3–23.2 FPS`**, `763–786` main draw calls.

### Remaining Limitations & Unverified Items
- **`60 FPS` target on `high` @ 1080p is NOT yet met** (`33.9–39.0 FPS` achieved; `low` reaches `56.1–57.1 FPS`). Further CPU draw-call reduction (legacy `world` city batching, `heroStreet` shop-signboard atlas, lower-poly distant `cabin` LOD) is needed to lock `high` at 60 FPS.
- **No external staged assets present:** `web/public/assets/staging/` is empty and `reference/` photos do not exist on disk — high-poly replacement GLBs for traffic vehicles, auto-rickshaws, riders, bicycles, cows/dogs, pedestrians, and scanned trees were not installed.
- **Driver cabin displays appear dark in standalone preview** because face lock keeps `Ignition OFF` until authenticated (matching `hero_round0`).
- **`torch 2.7.1+cu118`** remains installed in `.venv` (upgrading to `cu128` for native RTX 5050 `sm_120` CUDA and guarding `start_simulator.bat` line 24 are still pending).
- **Live backend + YOLO perception latency & recall** were not re-measured in standalone `?ai=0` screenshot mode.


## 18. Local 3D Indian Vehicle Fleet Integration (2026-12-30)
- Inspected `D:\Games\Ripper\Downloads` (read-only) and exported all **5** local archives via Blender 5.3.1 into `web/public/assets/vehicles/indian/` (`34` manifest entries + posed `rider_propshop.glb` + `scania_touring_2026_lod1.glb`; `50` total models in `manifest.json`).
- Replaced procedural primitive auto-rickshaws & motorcycle riders in `web/src/three/fleet.ts` with real GLBs (`tuktuk_nirmal`, `in_rickshaw_01..04`, built-in Indian riders on `in_motorbike_01..03`, posed `rider_propshop.glb` on `hdr_motorbike_01` + Poly Pizza two-wheelers).
- Fixed Ripper atlas linkage for all 31 `Bus Simulator India` models (24 PNGs re-linked by mesh name), fixed `IN_SUV_02/03` body wheel-suffix naming, fixed `*_01` wheel/light rule order (`in_hatchback_01`, `in_luxury_01`, `in_suv_01`), split 6 wheels on `scania_touring_2026.glb` (`463,971` → `184,578` tris) with dedicated `coach` physics/lighting, and split 3 wheels on `tuktuk_nirmal.glb`.
- Verified in headed Edge WebGL2 on RTX 5050 (`1920×1080` High): `38.0 / 33.4 / 42.0 FPS` at `60 / 120 / 180` vehicles (`4.9–5.4 GB` VRAM), real ID-pass GT boxes + unmodified `yolo26s_coco.pt` detections (`motorcycle 0.84`, `person 0.69`, `car 0.90`, `truck 0.68`), `npm run build` clean (`2.65 s`), `pytest`: `288 passed, 2 failed, 16 skipped` (1 sandbox `WinError 5` on `Ultralytics/settings.json`, 1 pre-existing `_confirm_camera_only`).
- Full report: `D:\Games\OG Project\LOCAL_FLEET_INTEGRATION_REPORT.md` & `reports/ASSET_INVENTORY.md`. Visuals: `reports/visual/local_fleet_v1/`.


## 19. Tesla Cybercab Hero Autonomous Vehicle (`visual-realism-v3`, 2026-12-30)
- **Assets inspected locally (`D:\Games\Ripper\Downloads`, unmodified):** Ref 1 `Daniel_Theurich` (*Tesla Cybercab Robotaxi Interior+Exterior*, `897k` polys, butterfly-door animation clip, non-CC commercial Gumroad asset) & Ref 2 `5th-Dimension` (*CyberCab Tesla Car*, `Standard` \$19.00, used as visual design reference only). Written non-redistribution notice in `web/public/assets/models/Cybercab/LICENSES.md` and `THIRD_PARTY.md`.
- **Hero integration (`web/src/three/cybercab.ts`, `main.ts`, `cameraControllers.ts`, `weather.ts`):** Exported `cybercab.glb` (`12.78 MB`, `528,109` tris, body/doors/interior undecimated), Ref 2 satin champagne-gold clearcoat paint, obsidian splitters, real curved front/rear LED light bars, `TN 09 AV 26` plate, live `640×400` center touchscreen replacing corrupted Ref 1 screen texture, warm-graphite inner door cards, cream lounge seats, independent 4-wheel spin & front steering pivots, exact Ref 1 butterfly-door quaternion slerp hinges, `EGO_LAYER` isolation (zero AI camera/LiDAR occlusion), persistent `wipersEnabled` flag hiding legacy wipers, `pickup`/`dropoff` passenger state machine, `nav.onArrive` auto drop-off trigger, and moving-door / `commandGate` safety interlocks.
- **Honest architecture note:** Repo uses Three.js + React + FastAPI Python (not ROS 2 or AWSIM).
- **Verified (`npm --prefix web run build` `2.50 s`, `scripts/verify_cybercab.py` on RTX 5050 `1920×1080` High / `density=110`):** **`55.7 FPS`**, `16.1 ms` frame CPU, `736` draw calls, `996k` tris, **`3,686 MiB` VRAM**, **`0` errors**, auth-lock checks passed, smooth butterfly-door video verified (`cybercab_doors_anim.webm`, `MAE open vs closed = 6.04`, `end vs start = 0.95`), AI camera clean.
- Full report: `D:\Games\OG Project\CYBERCAB_HERO_REPORT.md`. Visuals & video: `reports/visual/cybercab_v1/`.


## 20. PBR Enhancement, Repaired TATA Truck & Per-Category Physics (`visual-realism-v3`, 2026-12-30)
- **Repaired `tata_truck_tripo.glb` (Blender 5.3.1, from untouched source):** eliminated un-welded decimation tearing (`35,634` intact body faces), trimmed melted overhead tubes + headboard spikes, added straight red steel canopy frame & rim caps, steel C-channel chassis/fuel tank/mudflaps, 4 separated circular commercial wheel assemblies (dual-tyre rear drive axle + single front steer, 10 lug nuts), and packed a `1024²` ORM roughness/metallic map. Fixed upright storm-drain grate Euler bug in `heroStreet.ts`.
- **Complete PBR & Reflection System (`web/src/three/pbr.ts`, `assets.ts`, `fleet.ts`, `cybercab.ts`, `daynight.ts`):** `0/50` fleet GLBs shipped normal/roughness/metallic/AO maps. Added max anisotropy, cached procedural normal/roughness maps (micro-flake paint, treaded rubber, brushed alloy rim, canvas weave), pixel-level atlas classification (keeping motorcycle rider clothes & auto-rickshaw vinyl roofs matte, smoothing SUV windshield ramps), rain-wetness clearcoat sheen, layered contact+tyre AO decals, distinct brushed champagne-titanium Cybercab aero wheel discs, and a shared real-time `CubeCamera` `LiveReflectionProbe` (excluding `EGO_LAYER`).
- **Hero Motion Blur (`atmosphere.ts`):** screen-only velocity `ShaderPass` bypassed completely at rest (`enabled = false`); `center_mae = 0.417` vs `edge_mae = 5.402` at `100 km/h`; AI camera verified crisp (`ai_laplacian_var = 824.9`, zero blur/occlusion).
- **Per-Category Physics (`web/src/three/vehiclePhysics.ts`, `traffic.ts`):** 12 documented categories (empty/loaded TATA truck, Scania 3-axle coach, city bus, pickup, auto-rickshaw 3-wheel, leaning motorcycle/scooter, SUV, sedan, hatchback, Cybercab), Ackermann steering, wet-road tyre μ drop, aero/rolling forces, road-bump suspension response. `scripts/verify_vehicle_physics.ts`: **`22/22 passed`**.
- **GPU Instancing & 2-Tier LOD (`fleet.ts`):** LOD0 `< 58 m` shadow-casting + live wheel animation; LOD2 `>= 58 m` `castShadow = false` (collision/LiDAR boxes unchanged).
- **Verified (`1920×1080` High, `density=120`, RTX 5050, `50/50` loaded):** **`29.5 FPS`** (`[29.46, 29.12, 29.82]`), `1,202` draw calls (`-24.5%`), `2,419,839` tris (`-11.8%`), **`5,877 MiB` VRAM** (`-240 MiB`), **`0` errors**.
- Full report: `D:\Games\OG Project\GODMODE_PBR_TRUCK_PHYSICS_REPORT.md`. Screenshots: `reports/visual/godmode_v1/{before,after,after_final}/`.

## 21. Quick Fixes, Reference-1 Cybercab Cockpit, Indian Vegetation & Pilot Heavy Truck (2026-12-30)
- **Single Sound (OFF by default):** Consolidated `SimAudio`, `EngineSound`, and `hornSound()` into `web/src/three/audio.ts` (`muted = true` default); disabled duplicate `EngineSound(false)` in `cabin/index.ts`.
- **Fleet Cleanup & UI Controls:** Kept **34** `indian/` models in `web/public/assets/vehicles/manifest.json` (removed 16 legacy entries, files kept on disk); added live **Traffic Level slider** + **Sound Off/On** + **Cinematic** inside `TimePill` (`web/src/three/nav/NavUI.tsx`, `traffic.ts`); kept `scania_touring_2026` 100% original (skipped PBR/envMap overrides in `fleet.ts`).
- **Cybercab Reference-1 Cockpit (`web/src/three/cybercabCockpit.ts`):** Mounted steering wheel, animated `DriverArms`, `1024×360` digital cluster (EV `%` gated by `ignition`), and left-offset nav tablet (`z = -0.095`, clear gap from cluster); removed old centered `CybercabLiveScreen`. Cybercab exterior, cream cabin, doors, pivot, and face lock untouched.
- **Multi-Species Indian Vegetation (`web/src/three/vegetation.ts`, `heroStreet.ts`, `city/geom.ts`, `kit.ts`):** Added `neem`, `banyan` (prop roots), `raintree`, `gulmohar`, `copperpod`, and `palm` with PBR fissured bark, compound alpha-cutout leaves, backlighting, and height-masked wind sway (`tree_wind_mae = 5.323`). Fixed disconnected citywide tree trunks/limbs in `city/geom.ts` via exact `Quaternion.setFromUnitVectors` (`addLimb`).
- **NPC Audit (`reports/npc_fleet_audit.md`):** Audited all **34** active GLBs — **KEEP:** `2`, **FIX:** `1` (`tuktuk_nirmal`), **REPLACE:** `31`.
- **Pilot Heavy Cargo Truck (`indian_cargo_truck_v1.glb`):** Modeled cleanly from scratch in Blender 5.3.1 (`9.5 × 2.5 × 3.5 m`, `15,504` tris, `839 KB`, `6` separated `1.05 m` wheels w/ dual rear tandem drive axles, `BHARAT-X` / `TN 09 GT 4821` / `"HORN OK PLEASE"`, roped tarpaulin, see-through cab w/ seated RHD driver, working lights). Swapped in for `tata_truck_tripo` in `manifest.json` + `LICENSES.md`. Verified 4 angles + unobstructed side + 7.8 s moving clip (`truck_v1_moving_short.mp4`).
- **Build & Runtime Check:** `npm --prefix web run build` passed (`6.13 s`, `0` errors); `786` draw calls, `1,104,025` tris, `ai_laplacian_var = 1039.4`, `0` JS errors. Note: Edge fell back to integrated `AMD Radeon(TM) 610M` (`9.4–9.7 FPS`) during this run instead of RTX 5050.
- Full report: `D:\Games\OG Project\FINAL_FIXES_COCKPIT_TREES_TRUCK_REPORT.md`. **Process gate:** waiting for user approval before upgrading any other NPC vehicles.

## 22. Audit Fixes, Security Hardening, Voice Reliability & Rendering Cleanup (2026-12-30)
- **Corrected stale facts in earlier sections:** `.venv/perception-cu128/.verified` is now present locally (native RTX 5050 CUDA side-load hook in `avsim/perception/worker.py`), `SurroundSafetyGate.check_route_maneuver()` is wired into `avsim/control/route_follower.py`, and wet-road grip/braking (`wetness`/`grip`) is implemented in `web/src/three/dynamics.ts`, `main.ts`, and `avsim/server/threejs_bridge.py`.
- **Repo protection & licenses:** Added `web/public/assets/models/Cybercab/`, `web/public/assets/vehicles/indian/`, and `reports/visual/` to `.gitignore` (note: previously staged entries in the git index must be unstaged manually before committing). Updated `THIRD_PARTY.md` to accurately reflect mixed local asset licenses and CC0 Neem assets.
- **Bridge, test parity & dead code:** Updated `tests/test_threejs_map.py` (`55.0 m` beyond-range fixture matching `near_m = THREE_LIDAR_RANGE_M = 50.0`, and `"wetness"` in `VEHICLE_KEYS`). Added `pickup` and `dropoff` to `VEHICLE_COMMANDS` in `avsim/server/threejs_bridge.py` and documented `headlights.flash` and `door.action`. Replaced hardcoded `50.0` with `THREE_LIDAR_RANGE_M` in `_lidar_roi`/`_rear_check`, and removed unused `SurroundSafetyGate._edge_clearance()`.
- **Gateway hardening (`avsim/server/app.py`, `avsim/petaledge/api.py`):** Hardened `recording_file()` against Windows backslash traversal via `Path.resolve()` containment; added `JSONDecodeError` handling to `/ws`, `/ws/three`, and `/ws/petaledge`; added `_same_origin_or_local()` checks to `/ws`, `/ws/three`, and `POST /api/three/command` (splitting internal `_dispatch_three_command()` for voice navigation).
- **Voice assistant (`face_voice_kit/voice_bot.py`, `api.py`, `link.ts`, `main.ts`):** Added `cancel_greeting()` wired to lock/disconnect, `reset_greeting()`, `announce_arrival()` wired to `nav.onArrive`, persistent `pygame.mixer` reuse (still never disrupting an existing mixer), `_prune_cache()` LRU eviction (`64` files / `20 MB`), expanded natural-language fillers, and routing-result confirmation before claiming `"Going to <dest>."`.
- **Rendering, leaks & realism:** Fixed `idPass()` LOD2 bug via `Car.instFar` (`traffic.ts`, `fleet.ts`, `main.ts`); widened `fleet.setSharedEnvMap()`; shared pedestrian contact shadow texture/material/geometry and smoothed kerb step (`peds.ts`); cached Cybercab materials (`cybercab.ts`) and disposed legacy materials on swap (`main.ts`); added live `VEG_SUN_DIR` uniform (`vegetation.ts`) fading backlighting at night; added EV motor inverter audio mode for Cybercab (`audio.ts`); updated truck labels to `BHARAT-X` (`vehiclePhysics.ts`); slowed closed `TimePill` polling to `1.5 s` (`NavUI.tsx`); removed dead `#panel` CSS (`three.html`). Kept `scania_touring_2026_lod1.glb` unwired because it merges 4 of 6 wheels.
- **Docs (`README.md`):** Added accurate `/three.html` keybinds, `8090` vs `8091` port note, and `voice_bot` Google STT privacy note.
