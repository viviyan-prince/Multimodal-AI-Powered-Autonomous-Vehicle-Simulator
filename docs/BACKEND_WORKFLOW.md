# Backend AI workflow — Three.js autonomous vehicle simulator

The current active system is a **software-in-the-loop (SIL)** simulator. This document describes the implemented data path, not a proposed automotive ECU architecture. Three.js owns virtual sensors, the ego vehicle and simulated actuators; Python owns driving perception, local planning and control. The browser also has independent collision-prevention logic.

![Backend software workflow](Backend_Workflow.png)

## 1. Driving control loop

```mermaid
flowchart TD
    subgraph SIM["Three.js / TypeScript — simulated vehicle and sensor front end"]
        CAM["Virtual front camera — JPEG, 960 × 540"]
        LID["Virtual 360° LiDAR — 720 rays, 50 m"]
        MAP["Static HD map + ego pose + route + driver / vehicle state"]
        TX["Synchronized binary sensor packet — nominal 20 Hz"]
        CAM --> TX
        LID --> TX
        MAP --> TX
    end
    subgraph SERVER["Python / FastAPI — port 8091"]
        RX["/ws/three — validate sequence, calibration, schema and ranges"]
        WORK["Separate perception worker — shared-memory frame ring"]
        YOLO["YOLO26s COCO + ByteTrack — boxes, classes, IDs"]
        CLOUD["LiDAR range projection / clustering — road ROI for fusion"]
        ROUTE["Localize on HD map; route follower, turn, roundabout and recovery; current raw scan gate"]
        FUSE["Scene fusion — associate camera / LiDAR; track objects, path occupancy, velocity, TTC"]
        SIGNAL["Traffic-light recognition from RGB + mapped heads"]
        PLAN["Decision engine — pure pursuit; ACC; road / curve speed; stop / yield constraints"]
        GATE["Safety — crossing prediction, raw scan, rear clearance, AEB and stale-data handling"]
        OUT["JSON action + safety status + diagnostics"]
        RX --> WORK --> YOLO --> FUSE
        RX --> CLOUD --> FUSE
        RX --> ROUTE --> FUSE
        RX --> SIGNAL --> PLAN
        FUSE --> PLAN --> GATE --> OUT
        ROUTE --> PLAN
    end
    TX --> RX
    subgraph ACT["Three.js / TypeScript — actuator command and feedback"]
        MAN["Manual keyboard / HUD / validated multimodal requests"]
        ARB{"Control arbitration — mode, auth, freshness"}
        LOCAL["Independent local protection — LiDAR swept footprint + kerb guard; slowdown / brake"]
        PHY["Gear / steering / signed propulsion-brake request → simulated bicycle dynamics (60 Hz)"]
        HUD["HUD, events, camera overlay and diagnostics"]
        MAN --> ARB
        ARB --> LOCAL --> PHY
    end
    OUT --> ARB
    OUT -.-> HUD
    LID -.-> LOCAL
    PHY --> CAM
    PHY --> LID
    PHY --> MAP
```

**Global vs. local planning:** The browser plans the shortest expected-time route over a directed city lane graph with turn, lane-change and junction-delay costs; the Python route follower converts route legs into local trackable reference paths and checks maneuver gaps. No global route is needed for lane-following autopilot. The route arbitration uses the previous fused scene projected to the current ego pose and the current raw scan; current same-frame fusion then supports longitudinal and lateral control.

## 2. Independent driver interaction pipeline

```mermaid
flowchart LR
    IO["Physical webcam / microphone"]
    PRE["Browser: face JPEG; MediaPipe hand landmarks; PCM audio"]
    WS["/ws/petaledge — FastAPI"]
    PROC["Separate PetalEdge Python sidecar — JSON-line IPC"]
    INF["InsightFace face match; TFLite gesture / door / audio classifiers"]
    FILTER["Authentication + confidence and temporal filtering; conflict / command validation"]
    DISPATCH["Common browser command dispatcher"]
    ARB["Manual / autopilot mode, gear, ignition, stop and ancillary commands"]
    IO --> PRE --> WS --> PROC --> INF --> FILTER --> DISPATCH --> ARB
    HUD["Keyboard mode commands / HUD / HTTP command relay"] --> DISPATCH
```

This cabin-sensor branch requests vehicle functions, not raw steering or brake actuator signals. Recognition availability depends on the loaded models and authentication configuration. Optional face enrollment and configuration remain local. Driving perception and cabin interaction are distinct pipelines.

## 3. Interfaces and timing

| Interface | Implemented contract |
|---|---|
| Session initialization | Hello message: static HD map v2, lanes/connectors/stops/signal heads, camera calibration, wheelbase and steering limits. |
| Driving sensor packet | WebSocket binary: 4-byte little-endian JSON length, UTF-8 JSON metadata, then JPEG bytes. Metadata includes sequence, simulation time, ego position and heading, speed, 720 normalized LiDAR ranges, mode, route and driver/vehicle state. |
| Coordinate system | Browser meters on X/Z ground plane, heading in radians, speed in m/s; backend map coordinates X=x, Y=-z. |
| Sensor acquisition | Nominal 20 Hz; 960 × 540 front RGB camera (60° horizontal FOV), 720 LiDAR rays (360°, 50 m range). Actual inference/round-trip cadence is load dependent. |
| Driving perception IPC | Shared-memory frame ring and bounded result queue; separate YOLO/ByteTrack process. Backend waits at most 75 ms for the current detection result. Older detections are not fused with a newer scan. |
| Driving action | JSON `action: {steer, throttleBrake, gear}`; steering and signed longitudinal request normalized to [-1, +1]; positive propulsion / negative brake. Action may be null, including ordinary manual driving. Includes sequence/age, objects, path, planning, alerts. |
| Local control | Fixed-step 60 Hz vehicle dynamics, nominal 20 Hz LiDAR; local swept-path braking and kerb guard remain separate from backend inference. Four arrow keys disengage autopilot; other ordinary keys do not trigger arrow-key takeover. Continuous manual steering/pedals are read directly from driver input. |
| Cabin interaction | `/ws/petaledge` for face/hand/audio inputs and prediction responses; sidecar JSON-lines IPC. `POST /api/three/command` relays requests to the same validated browser dispatcher. |

## 4. Safety boundaries

- Sensor-derived objects, not simulator actor ground truth, feed the driving AI. The static map and ego state are available for localization and route planning.
- Perception, decision and local safety protection are separate layers. Distant hazards should reduce speed; imminent swept-path conflicts can demand braking. The local emergency clearance target is approximately 0.30 m at rest; the trigger grows with speed to account for stopping distance. It is not an unconditional 30 cm braking threshold.
- Signal handling uses mapped signal-head locations and observed RGB lamp state. Unrecognized signals are handled conservatively. Roundabouts have gap/yield rules rather than fabricated signal states.
- Invalid/stale data inhibits acceleration; link/action loss while in autopilot enters a minimal-risk stop. An unusable map position or blocked recovery can prevent proceeding.
- The browser integrates simulated steering, acceleration and braking and feeds the resulting ego pose and simulated environment back to the next sensor tick. The safety logic has not been certified for real roads or proven collision-free across all scenarios.

**Hardware integration boundary:** There is no implemented CAN/CAN-FD, drive-by-wire ECU, PWM, real camera/LiDAR driver, physical brake controller, or independent hardware watchdog in this active driving loop. A physical implementation would need calibrated, time-synchronized sensor drivers; real localization; a separately validated actuator/feedback interface; a safety-rated independent emergency path; and hardware-in-the-loop validation. Webcam and microphone are real cabin inputs; driving camera and LiDAR are virtual.

## Code traceability

| Stage | Current implementation |
|---|---|
| Startup, transport | `start_simulator.bat`, `avsim/server/app.py`, `web/src/three/ailink.ts` |
| Sensor/actuation orchestration | `web/src/three/main.ts`, `web/src/three/dynamics.ts`, `web/src/three/lidarBrake.ts` |
| Driving session | `avsim/server/threejs_bridge.py` |
| Perception | `avsim/perception/client.py`, `avsim/perception/worker.py`, `avsim/perception/perception_engine.py`, `avsim/ipc/shm_ring.py` |
| Map and navigation | `web/src/three/city/network.ts`, `web/src/three/nav/route.ts`, `avsim/sim/threejs_map.py`, `avsim/control/route_follower.py`, `avsim/control/recovery.py` |
| Fusion, traffic signal, control | `avsim/fusion/scene.py`, `avsim/fusion/path.py`, `avsim/control/signal_planner.py`, `avsim/control/decision.py` |
| Safety | `avsim/control/crossing.py`, `avsim/control/safety_gate.py`, `avsim/control/supervisor.py` |
| Cabin interaction | `avsim/petaledge/api.py`, `avsim/petaledge/sidecar.py`, `web/src/petaledge/controller.ts`, `web/src/petaledge/engine.ts` |

