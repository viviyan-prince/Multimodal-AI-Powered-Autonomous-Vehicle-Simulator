"""Regression tests for the 6 verified emergency-braking fixes.

1. AEB latch, HOLD and safe-release state machine (backend + browser LidarBrake).
2. Pedestrian crossing protection (avoid stopping into side-impact zone).
3. Full swept planned-path corridor replacing single-arc path_net_range.
4. Fail-safe handling of NaN, Infinity, empty and invalid LiDAR scans.
5. Reconciled TTC partial/full stages vs stopping-distance AEB.
6. Zero target-speed clamp (0 km/h must not become 10 km/h).

Virtual simulation tests only.
"""
from __future__ import annotations

import math
import subprocess
import tempfile
from pathlib import Path
from unittest import mock

import numpy as np
import pytest

from avsim.control.crossing import CrossingMonitor
from avsim.control.decision import (
    AEB,
    CRUISE,
    DecisionEngine,
    DecisionParams,
    path_net_range,
)
from avsim.eval import scenario_suite as suite
from avsim.fusion.scene import IN_PATH
from avsim.server import threejs_bridge as tb


class _FakeNav:
    def __init__(self, lane):
        self.current_lane = lane
        self.next_ref_lanes = []


class _FakeLane:
    def __init__(self):
        self.length = 200.0

    def local_coordinates(self, pos):
        return float(pos[0]), float(pos[1])

    def position(self, s, lat):
        return np.array([float(s), float(lat)])

    def state(self):
        return {"is_curve": False}


class _FakeAgent:
    def __init__(self, v_mps: float):
        self.position = np.array([0.0, 0.0])
        self.heading_theta = 0.0
        self.speed_km_h = v_mps * 3.6
        self.max_steering = 35.0
        self.navigation = _FakeNav(_FakeLane())


def _straight_path(length: float = 40.0, step: float = 1.0) -> np.ndarray:
    xs = np.arange(0.0, length + 1e-6, step)
    return np.column_stack([xs, np.zeros_like(xs)])


def _car_obj(range_m: float, closing_mps: float | None, is_vru: bool = False) -> dict:
    ttc = (range_m / closing_mps) if (closing_mps is not None and closing_mps > 0.3) else None
    return {
        "id": "H1",
        "category": "VRU" if is_vru else "VEHICLE",
        "class": "pedestrian" if is_vru else "car",
        "zone": IN_PATH,
        "x": range_m,
        "y": 0.0,
        "range_m": range_m,
        "path_lateral": 0.0,
        "speed_mps": 1.0 if is_vru else 0.0,
        "closing_mps": closing_mps,
        "ttc_s": ttc,
        "rel_vy": 0.0,
    }


def _scan_with_point(x: float, y: float, max_range: float = 50.0, n: int = 720) -> np.ndarray:
    cloud = np.ones(n, dtype=float)
    d = math.hypot(x, y)
    if d >= max_range:
        return cloud
    ang = math.atan2(y, x) % (2 * math.pi)
    idx = int(round(ang / (2 * math.pi) * n)) % n
    cloud[idx] = d / max_range
    return cloud


# ---------------------------------------------------------------------------
# 1. AEB latch, HOLD and safe-release state machine (backend)
# ---------------------------------------------------------------------------
def test_backend_aeb_holds_through_single_frame_dropout_and_requires_consecutive_clear():
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_release_frames=4, aeb_release_margin_m=2.0))
    path = _straight_path(40.0)
    agent = _FakeAgent(10.0)
    lane = _FakeLane()

    # Trigger AEB via close raw LiDAR obstacle
    blocked = _scan_with_point(12.0, 0.0)
    (_, thr), dbg = eng.act(agent, lane, {"objects": []}, path, blocked, 0.05, 0.05)
    assert dbg["aeb"] and thr == -1.0 and dbg["aeb_state"] == "ACTIVE"

    # Single-frame dropout -> MUST remain latched with full braking
    clear = np.ones(720, dtype=float)
    (_, thr), dbg = eng.act(agent, lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert dbg["aeb"] and thr == -1.0

    # Still fewer than aeb_release_frames consecutive clear frames -> still held (no positive throttle)
    for _ in range(2):
        (_, thr), dbg = eng.act(agent, lane, {"objects": []}, path, clear, 0.05, 0.05)
        assert thr <= 0.0 and dbg["aeb_state"] != "IDLE"

    # 4th consecutive valid clear frame -> releases cleanly
    (_, thr), dbg = eng.act(agent, lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert not dbg["aeb"] and dbg["aeb_state"] == "IDLE"


def test_backend_aeb_hold_at_standstill_until_safe_release():
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_release_frames=3, aeb_release_margin_m=2.0))
    path = _straight_path(40.0)
    lane = _FakeLane()
    blocked = _scan_with_point(3.0, 0.0)

    # Trigger while moving
    (_, thr), dbg = eng.act(_FakeAgent(5.0), lane, {"objects": []}, path, blocked, 0.05, 0.05)
    assert dbg["aeb"] and thr == -1.0

    # Reach standstill with obstacle still inside release margin (3.0 < 5.0 + 2.0) -> HOLD (braked, no accel)
    (_, thr), dbg = eng.act(_FakeAgent(0.0), lane, {"objects": []}, path, blocked, 0.05, 0.05)
    assert dbg["aeb_state"] == "HOLD" and thr <= -0.6

    # Clear scan -> must wait 3 consecutive clear frames before releasing
    clear = np.ones(720, dtype=float)
    for i in range(2):
        (_, thr), dbg = eng.act(_FakeAgent(0.0), lane, {"objects": []}, path, clear, 0.05, 0.05)
        assert dbg["aeb_state"] == "HOLD" and thr <= 0.0
    (_, thr), dbg = eng.act(_FakeAgent(0.0), lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert dbg["aeb_state"] == "IDLE"


# ---------------------------------------------------------------------------
# 2. Pedestrian crossing protection (stationary side-impact buffer)
# ---------------------------------------------------------------------------
def test_crossing_monitor_keeps_pedestrian_stopped_short_of_ego_side():
    mon = CrossingMonitor()
    path = np.array([[0.0, 0.0], [25.0, 0.0]])
    angles = np.arange(720) * (math.pi / 360.0)

    def ped_scan(x, y):
        act = suite.Actor(1, "pedestrian", "person", x, y, 0.0, 1.2, 0.65, 0.65, 1.7)
        return suite._ray_boxes_intersect(0.0, 0.0, np.cos(angles), np.sin(angles), [act], 50.0) / 50.0

    # Pedestrian walking from left toward a stationary/slow ego ahead of the front bumper
    assert mon.update(ped_scan(8.0, 3.0), [0.0, 0.0], 0.0, 0.5, path, 0.0) is None
    gap = mon.update(ped_scan(8.0, 2.55), [0.0, 0.0], 0.0, 0.5, path, 0.3)
    assert gap is not None and gap < 6.0


def test_crossing_monitor_detects_fast_perpendicular_vehicle():
    mon = CrossingMonitor()
    path = np.array([[0.0, 0.0], [25.0, 0.0]])
    angles = np.arange(720) * (math.pi / 360.0)

    def car_scan(x, y):
        # 9.5 m/s perpendicular crossing car (similar to seed 34)
        act = suite.Actor(7, "vehicle", "car", x, y, math.pi / 2, 9.5, 4.2, 1.8, 1.5)
        return suite._ray_boxes_intersect(0.0, 0.0, np.cos(angles), np.sin(angles), [act], 50.0) / 50.0

    assert mon.update(car_scan(5.0, -14.0), [0.0, 0.0], 0.0, 2.0, path, 0.0) is None
    gap = mon.update(car_scan(5.0, -11.15), [0.6, 0.0], 0.0, 2.0, path, 0.3)
    assert gap is not None and gap < 4.0


# ---------------------------------------------------------------------------
# 3. Full swept planned-path corridor replacing single circular arc
# ---------------------------------------------------------------------------
def test_path_net_range_detects_current_front_footprint_before_turn():
    cloud = np.ones(720)
    cloud[0] = 2. / 50.
    path = np.array([[0., 0.], [0., 2.], [0., 4.]])
    assert path_net_range(cloud, path, .97, 50., front_m=2.12) == 0.
    cloud[0], cloud[360] = 1., 2. / 50.
    assert path_net_range(cloud, path, .97, 50., front_m=2.12) == 50.


def test_path_net_range_full_polyline_rejects_off_path_wall_on_turn():
    # Straight 18 m, then left turn (R = 15 m). At x = 26 m, the turn centreline is already
    # ~2.3 m left (strictly outside half_width = 1.2 m), so a wall at (26, 0) is OFF path.
    path = np.vstack([
        np.column_stack([np.linspace(0, 18, 19), np.zeros(19)]),
        np.column_stack([18 + 15 * np.sin(np.linspace(0.08, 1.1, 20)),
                         15 * (1 - np.cos(np.linspace(0.08, 1.1, 20)))]),
    ])
    cloud = _scan_with_point(26.0, 0.0)
    assert path_net_range(cloud, path, 1.2, 50.0) == pytest.approx(50.0)

    # Real obstacle ON the curved left branch MUST be detected
    tx, ty = float(path[28, 0]), float(path[28, 1])
    cloud_on = _scan_with_point(tx, ty)
    r = path_net_range(cloud_on, path, 1.2, 50.0)
    assert 20.0 < r < 30.0

    # Obstacle behind ego MUST be ignored
    assert path_net_range(_scan_with_point(-5.0, 0.0), path, 1.2, 50.0) == pytest.approx(50.0)


# ---------------------------------------------------------------------------
# 4. Safe handling of NaN, Infinity, empty and invalid LiDAR scans
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("bad_cloud", [
    np.array([]),
    np.full(720, float("nan")),
    np.full(720, float("inf")),
    np.full(720, -0.1),
])
def test_path_net_range_and_decision_fail_safe_on_invalid_lidar(bad_cloud):
    path = _straight_path(30.0)
    assert path_net_range(bad_cloud, path, 1.2, 50.0) == 0.0

    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0))
    (_, thr), dbg = eng.act(_FakeAgent(10.0), _FakeLane(), {"objects": []}, path, bad_cloud, 0.05, 0.05)
    assert dbg["aeb"] and dbg["aeb_source"] == "lidar_invalid" and thr == -1.0


def test_browser_lidar_brake_latch_and_invalid_scans(tmp_path):
    root = Path(__file__).resolve().parents[1]
    esbuild = root / "web/node_modules/esbuild/bin/esbuild"
    if not esbuild.exists():
        pytest.skip("Install web dependencies for browser LiDAR tests")
    ts_src = tmp_path / "check_lidar_safety.ts"
    ts_src.write_text(f"""
import assert from "node:assert/strict";
import {{ LidarBrake }} from {str(root / "web/src/three/lidarBrake.ts")!r};

const pose = {{ v: 10, steer: 0, gear: "D", L: 4.24, W: 1.78 }};
const clear = new Float32Array(720).fill(1);
const occ = new Float32Array(720).fill(1);
occ[0] = 8 / 50;

// 1) Invalid scans MUST fail safe (return true) and set invalidScan=true
for (const bad of [
  new Float32Array(0),
  new Float32Array(720).fill(NaN),
  new Float32Array(720).fill(Infinity),
  new Float32Array(720).fill(-0.1),
]) {{
  const m = new LidarBrake();
  assert.equal(m.update(pose, bad, 50), true, "invalid scan must brake");
  assert.equal(m.invalidScan, true, "invalidScan flag must be set");
}}

// 2) Latch & consecutive clear frames: 1-frame dropout must NOT release
const mon = new LidarBrake();
assert.equal(mon.update(pose, occ, 50), true);
assert.equal(mon.update(pose, clear, 50), true, "1-frame drop must stay latched");
assert.equal(mon.update(pose, new Float32Array(720).fill(NaN), 50), true, "invalid resets clear count");
for (let i = 0; i < 4; i++) {{
  assert.equal(mon.update(pose, clear, 50), true, "must stay latched before 5 clear frames: " + i);
}}
assert.equal(mon.update(pose, clear, 50), false, "releases on 5th consecutive valid clear scan");
console.log("BROWSER_SAFETY_OK");
""", encoding="utf-8")
    out = tmp_path / "check_lidar_safety.mjs"
    subprocess.run(["node", str(esbuild), str(ts_src), "--bundle", "--platform=node", "--format=esm",
                    f"--outfile={out}"], check=True)
    res = subprocess.run(["node", str(out)], check=True, capture_output=True, text=True)
    assert "BROWSER_SAFETY_OK" in res.stdout


# ---------------------------------------------------------------------------
# 5. Reconcile TTC partial / full stages vs stopping-distance AEB
# ---------------------------------------------------------------------------
def test_ttc_partial_and_full_stages_are_not_shadowed():
    path = _straight_path(50.0)
    clear = np.ones(720, dtype=float)
    lane = _FakeLane()

    # Car closing at 10 m/s:
    # stopping_distance(10) = 5 + 5 + 12.5 = 22.5 m (TTC = 2.25 s)
    # range = 29 m -> TTC = 2.9 s (< 3.2 s) -> warning (no AEB)
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_relative_speed=True))
    (_, thr), dbg = eng.act(_FakeAgent(10.0), lane, {"objects": [_car_obj(29.0, 10.0)]}, path, clear, 0.05, 0.05)
    assert dbg["ttc_stage"] == "warning" and not dbg["aeb"]

    # range = 24 m -> TTC = 2.4 s (< 2.6 s, > 22.5 m) -> active PARTIAL TTC braking (-0.5)
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_relative_speed=True))
    (_, thr), dbg = eng.act(_FakeAgent(10.0), lane, {"objects": [_car_obj(24.0, 10.0)]}, path, clear, 0.05, 0.05)
    assert dbg["ttc_stage"] == "partial" and not dbg["aeb"] and thr <= -0.5

    # range = 20 m -> TTC = 2.0 s (< stopping_distance=22.5 m) -> FULL AEB (-1.0)
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_relative_speed=True))
    (_, thr), dbg = eng.act(_FakeAgent(10.0), lane, {"objects": [_car_obj(20.0, 10.0)]}, path, clear, 0.05, 0.05)
    assert dbg["aeb"] and thr == -1.0

    # VRU closing at 10 m/s: range = 30 m -> TTC = 3.0 s (< 2.6 * 1.3 = 3.38 s) -> partial (-0.5)
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_relative_speed=True))
    (_, thr), dbg = eng.act(_FakeAgent(10.0), lane, {"objects": [_car_obj(30.0, 10.0, is_vru=True)]}, path, clear, 0.05, 0.05)
    assert dbg["ttc_stage"] == "partial" and not dbg["aeb"] and thr <= -0.5

    # Static / unknown closing speed MUST still trigger stopping_distance AEB
    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_relative_speed=True))
    (_, thr), dbg = eng.act(_FakeAgent(10.0), lane, {"objects": [_car_obj(18.0, None)]}, path, clear, 0.05, 0.05)
    assert dbg["aeb"] and dbg["aeb_source"] == "stopping_distance" and thr == -1.0


# ---------------------------------------------------------------------------
# 6. Zero target-speed clamp (0 km/h stays 0 km/h)
# ---------------------------------------------------------------------------
def test_set_kmh_zero_is_preserved():
    graph = suite.CityGraph(suite.load_v2_map())
    lane = graph.lanes["EW-520+1"]
    ex, ey = lane.position(15.0, 0.0)
    eh = float(lane.heading_theta_at(15.0))
    perc = suite._StubPerception(960, 540)
    frame = np.zeros((540, 960, 3), dtype=np.uint8)
    with tempfile.TemporaryDirectory() as tmp, \
            mock.patch.object(tb, "PerceptionClient", return_value=perc), \
            mock.patch.object(tb, "RECORDINGS_DIR", Path(tmp)), \
            mock.patch.object(tb.cv2, "imdecode", side_effect=lambda *a, **k: frame):
        sess = tb.ThreeJsAISession({
            "map": graph.data, "set_kmh": 0.0,
            "camera": {"width": 960, "height": 540, "hfov_deg": 60.0, "vfov_deg": 35.98,
                       "height_m": 1.32, "forward_m": 0.45},
        })
        rep = sess.step({
            "seq": 1, "t": 0.05, "mode": "AUTOPILOT", "set_kmh": 0.0,
            "pose": {"x": float(ex), "z": -float(ey), "h": eh, "v": 0.0},
            "lidar": [1.0] * 720,
        }, b"x")
        assert sess.decision.p.set_speed_kmh == 0.0
        assert rep["decision"]["target_kmh"] == 0.0
        assert rep["action"]["throttleBrake"] <= 0.0
 
def test_threejs_camera_only_ttc_is_not_full_emergency():
    from avsim.server.threejs_bridge import make_decision
    eng = make_decision(40)
    path = _straight_path(50.)
    lane = _FakeLane()
    scene = {"objects": [_car_obj(5., 10.)]}
    (_, throttle), dbg = eng.act(_FakeAgent(10.), lane, scene, path, np.ones(720), .05, .05)
    assert not dbg["aeb"] and dbg["ttc_stage"] == "partial"
    assert -1. < throttle < 0.
    near = np.ones(720)
    near[0] = 3. / 50.
    (_, throttle), dbg = eng.act(_FakeAgent(10.), lane, scene, path, near, .05, .05)
    assert dbg["aeb"] and throttle == -1.

 
def test_threejs_motorcycle_gap_and_adjacent_pedestrian():
    from avsim.server.threejs_bridge import make_decision
    from avsim.control.supervisor import SafetySupervisor, SupervisorParams
    path = _straight_path(50.)
    lane = _FakeLane()
    moto = _car_obj(12.1, 0., is_vru=True)
    moto.update({"class": "motorcycle", "speed_mps": 0.})
    (_, throttle), dbg = make_decision(40).act(_FakeAgent(0.), lane, {"objects": [moto]}, path, np.ones(720), .05, .05)
    assert dbg["target_kmh"] > 5 and throttle > 0 and not dbg["aeb"]
    ped = _car_obj(30., 0., is_vru=True)
    ped.update({"id": "ped", "zone": "ADJACENT_RIGHT", "path_lateral": -3.5, "y": -3.5})
    eng = make_decision(40)
    (_, throttle), dbg = eng.act(_FakeAgent(0.), lane, {"objects": [ped]}, path, np.ones(720), .05, .05)
    assert dbg["target_kmh"] == 40 and dbg["reason"] == "set_speed" and throttle > 0
    sup = SafetySupervisor(SupervisorParams(path_only_alerts=True))
    for i in range(6):
        alerts = sup.evaluate(i*.1, {"objects": [ped]}, None, 10., None, 4., (False, False), False, False)
        assert not any(a["code"] == "PEDESTRIAN" for a in alerts)
    ped["zone"] = "IN_PATH"
    for i in range(6, 10):
        alerts = sup.evaluate(i*.1, {"objects": [ped]}, None, 10., None, 4., (False, False), False, False)
    assert any(a["code"] == "PEDESTRIAN" for a in alerts)


def test_threejs_stopped_beside_traffic_can_restart():
    from avsim.server.threejs_bridge import make_decision
    path = _straight_path(50.)
    eng = make_decision(40)
    adjacent = _car_obj(5.2, 5.)
    adjacent.update({"zone": "ADJACENT_RIGHT", "path_lateral": -3.4, "y": -3.4})
    raw = _scan_with_point(4., -2.2)
    for _ in range(8):
        (_, throttle), dbg = eng.act(_FakeAgent(0.), _FakeLane(), {"objects": [adjacent]}, path, raw, .05, .05)
        assert not dbg["aeb"] and dbg["target_kmh"] == 40 and throttle > 0
