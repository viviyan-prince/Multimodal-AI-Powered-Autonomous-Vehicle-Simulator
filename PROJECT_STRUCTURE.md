# Project Structure Map

This repository keeps its existing Python package (`avsim/`) and Vite/TypeScript paths intact so imports, launchers, and tests keep working without touching the backend AI workflow. Use this guide to jump straight to **models**, **simulation**, **backend**, **safety engine**, **voice/face**, **assets**, and **docs**.

---

## 1. AI Models (`models/`, `web/public/mediapipe/`)

| Path | Role | Tracked in Git |
|---|---|---|
| `models/yolo26s_coco.pt` | Pretrained YOLO26s COCO object detector (default for Three.js) | Yes |
| `models/model_card.json` | Detector metadata | Yes |
| `models/best.pt` | Optional legacy fine-tuned YOLO26s (MetaDrive view only) | No |
| `models/petaledge/gesture.pe` | Hand-gesture classifier (ON / OFF) | Yes |
| `models/petaledge/door-command.pe` | Door gesture classifier (Open / Close) | Yes |
| `models/petaledge/audio.pe` | Keyword voice-command classifier | Yes |
| `models/petaledge/face-detection-tflite-1.pe` | Face detector package | No (ignored) |
| `models/petaledge/face.pxe` | Optional private face-recognition enrollment data | **Never** |
| `web/public/mediapipe/` | MediaPipe 0.10.35 hand-landmarker runtime & model (checksummed) | Yes |

## 2. Backend Code (`avsim/server/`, `avsim/perception/`, `avsim/ipc/`, `avsim/recording/`)

| Path | Role |
|---|---|
| `avsim/server/__main__.py` | CLI entry point (`python -m avsim.server`, default port `8090`; `start_simulator.bat` sets `8091`) |
| `avsim/server/app.py` | FastAPI gateway, REST APIs, `/ws`, `/ws/three`, recording endpoints, origin & path-traversal checks |
| `avsim/server/threejs_bridge.py` | Three.js sensor packet pipeline, `VEHICLE_COMMANDS` registry, session lifecycle |
| `avsim/server/session.py`, `sim_process.py` | Legacy MetaDrive server session management |
| `avsim/perception/worker.py` | Isolated YOLO26s + ByteTrack process (auto-loads `.venv/perception-cu128` when `.verified` exists) |
| `avsim/perception/perception_engine.py` | YOLO26s + ByteTrack engine and device selection (`auto_device`) |
| `avsim/perception/client.py`, `class_map.py`, `signal_state.py` | Shared-memory IPC client, class mapping, camera signal-state classifier |
| `avsim/ipc/shm_ring.py` | Shared-memory ring buffer for camera frames |
| `avsim/recording/recorder.py`, `overlay.py` | MP4 + telemetry + event recording |
| `avsim/paths.py`, `avsim/config/scenarios.py` | Repo-relative paths and legacy scenario presets |

## 3. Safety Engine (`avsim/control/`, `avsim/fusion/`, `web/src/three/lidarBrake.ts`)

| Path | Role |
|---|---|
| `avsim/control/decision.py` | `DecisionEngine`: pure-pursuit steering, ACC, TTC stages, 7-state `aeb_phase` latch/hold/safe-release, raw LiDAR net |
| `avsim/control/safety_gate.py` | `PedestrianPredictor`, `plan_safe_stop()`, 360° 8-zone `SurroundSafetyGate` |
| `avsim/control/crossing.py` | `CrossingMonitor`: perpendicular pedestrian & fast cross-traffic detection |
| `avsim/control/supervisor.py` | `SafetySupervisor`: alert evaluation and priority rules |
| `avsim/control/route_follower.py`, `turn_planner.py`, `signal_planner.py`, `recovery.py`, `baseline.py` | Route tracking, junction turns, signal stopping, lane recovery, baseline controller |
| `avsim/fusion/scene.py`, `tracking.py`, `camera_model.py`, `lidar.py`, `path.py` | Camera–LiDAR fusion, object tracking, pinhole projection, LiDAR utilities, path geometry |
| `web/src/three/lidarBrake.ts` | Client-side independent 20 Hz swept-footprint LiDAR AEB, crossing velocity checks, invalid-scan fail-safe |

## 4. Simulation (`web/src/three/`, `avsim/sim/`)

| Path | Role |
|---|---|
| `web/three.html` | Primary Three.js simulator entry page (`/three.html`) |
| `web/src/three/main.ts` | Main 60 Hz physics / render loop, sensor capture (`20 Hz`), unified `command()` interface, `idPass()` GT capture |
| `web/src/three/dynamics.ts`, `vehiclePhysics.ts`, `gearbox.ts` | Ego dynamics (wet/dry grip, `guardKerb`, `trafficBrake`), per-category vehicle physics, 7-speed gearbox |
| `web/src/three/traffic.ts`, `peds.ts`, `fleet.ts`, `assets.ts` | IDM traffic, pedestrians (shared shadows, smooth kerb step), GPU-instanced GLB fleet |
| `web/src/three/cybercab.ts`, `cybercabCockpit.ts`, `petalCar.ts`, `carConcept.ts`, `cabin/` | Hero Cybercab robotaxi & cockpit rig, legacy PetalBot fallback & cabin |
| `web/src/three/city/` (`layout.ts`, `network.ts`, `geom.ts`, `signs.ts`) | City road graph, lane geometry, roundabout & junction connectors |
| `web/src/three/nav/` (`nav.ts`, `route.ts`, `mapdraw.ts`, `NavUI.tsx`, `nav.css`) | Browser route planning, minimap, navigation UI & `TimePill` environment popover |
| `web/src/three/heroStreet.ts`, `street.ts`, `procedural.ts`, `vegetation.ts`, `neemPilot.ts`, `pbr.ts`, `kit.ts` | Procedural world, PBR materials, live reflection probe, multi-species Indian vegetation |
| `web/src/three/atmosphere.ts`, `daynight.ts`, `weather.ts`, `audio.ts` | HDRI sky, CSM shadows, post-FX, day/night cycle, rain/wipers, Web Audio synth (`evMode` + ICE) |
| `web/src/three/sensors.ts`, `ailink.ts`, `cameraControllers.ts`, `hud.tsx`, `turnIndicator.ts`, `cockpit.ts` | Virtual RGB camera + 720-ray LiDAR, `/ws/three` link, 360° camera rigs, HUD, turn signals |
| `avsim/sim/` | Legacy MetaDrive simulator backend (`env.py`, `loop.py`, `lanes.py`, `threejs_map.py`, etc.) |
| `web/src/App.tsx`, `drive/`, `hud/`, `screens/`, `web/index.html` | Legacy MetaDrive web UI (`/`) |

## 5. Driver Auth, Gestures & Voice (`avsim/petaledge/`, `petaledge_runtime/`, `web/src/petaledge/`, `face_voice_kit/`)

| Path | Role |
|---|---|
| `avsim/petaledge/` (`api.py`, `auth.py`, `config.py`, `sidecar.py`) | `/ws/petaledge` socket, face-lock state machine, config loader, sidecar launcher |
| `petaledge_runtime/` (`__main__.py`, `face.py`, `gesture.py`, `audio.py`, `packages.py`, `tflite_model.py`, `ported/`) | Isolated CPU-only runtime (`.venv-petaledge`) for face/gesture/audio models |
| `web/src/petaledge/` (`main.ts`, `link.ts`, `camera.ts`, `gesture.ts`, `voice.ts`, `controller.ts`, `engine.ts`, `ui.tsx`, `ported/`) | Browser webcam/mic capture, MediaPipe hands, PetalEdge UI & command mapping |
| `face_voice_kit/` (`voice_bot.py`, `FaceScanOverlay.tsx`, `face_scan.css`, `tsconfig.json`, `README.md`) | Standalone voice assistant (`edge-tts` + `pyttsx3` + Google STT) and reusable face-scan overlay |

## 6. 3D Assets (`web/public/assets/`)

| Path | Contents | Git status |
|---|---|---|
| `web/public/assets/vehicles/manifest.json`, `LICENSES.md` | Active 34-model Indian vehicle roster & attribution | Tracked |
| `web/public/assets/vehicles/indian/` | Local fleet GLBs (`scania_touring_2026`, `tuktuk_nirmal`, `indian_cargo_truck_v1`, `rider_propshop`, `in_*.glb`) | **Gitignored (local only)** |
| `web/public/assets/models/Cybercab/` | Local Tesla Cybercab hero GLB & metadata | **Gitignored (restricted)** |
| `web/public/assets/models/CarConcept/` | Khronos CarConcept (CC-BY-4.0) | Tracked |
| `web/public/assets/trees/neem/` | Procedural Neem LOD0/LOD1 GLBs & PBR maps (CC0) | Tracked |
| `web/public/assets/pbr/`, `hdri/`, `pedestrians/`, `cockpit/`, `staging/` | Poly Haven CC0 PBR/HDRI textures, Quaternius pedestrians, cockpit textures, staging README | Tracked |

## 7. Configuration, Launchers, Scripts & Tests

| Path | Role |
|---|---|
| `start_simulator.bat` | One-click Windows setup & launcher (default `AVSIM_PORT=8091`) |
| `pyproject.toml`, `uv.lock`, `web/package.json`, `web/vite.config.ts`, `web/tsconfig.json` | Python & frontend build/dependency manifests |
| `config/petaledge.json` | Shared auth/gesture/voice mappings (never commit `config/petaledge.local.json`) |
| `scripts/check_files.py`, `scripts/startup_cache.py` | Setup integrity & incremental web-build checks |
| `scripts/verify_vehicle_physics.ts`, `scripts/threejs_autopilot_eval.py`, etc. | Verification, eval, and helper utilities |
| `tests/` | `pytest` suite (`test_threejs_map.py`, `test_threejs_pipeline.py`, `test_voice_bot.py`, `test_safety_gate.py`, `test_aeb_fixes.py`, `test_no_ground_truth_leak.py`, `three_braking.ts`, `three_navigation.ts`, etc.) |
| `avsim/eval/` | Headless scenario benchmark (`scenario_suite.py`), map sync (`threejs_v2_map.json`), eval utilities |

## 8. Docs, Reports, Legacy & Local Archive

| Path | Role |
|---|---|
| `README.md`, `PROJECT_CONTEXT.md`, `WORK_DONE_SUMMARY.md`, `THIRD_PARTY.md`, `CREDITS.md` | User guide, agent context, session log, license tables |
| `docs/` | Architecture proposal, backend workflow, hardware integration guide |
| `reports/` | Engineering & benchmark reports (`.md` / `.json`) |
| `legacy/` | Read-only original Colab perception & training reference |
| `recordings/` | Runtime session recordings & event logs (**gitignored**) |
| `_archive_unwanted/` | Moved legacy Poly Pizza GLBs, unused HDRI/GLBs, one-off capture scripts, `reports/visual/`, stray caches (**gitignored**, indexed in `_archive_unwanted/MANIFEST.md`) |
