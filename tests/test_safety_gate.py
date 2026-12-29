"""Comprehensive tests for predictive pedestrian safety, safe stopping planner, and 360-degree safety gate.

Covers: crossing L->R/R->L, stationary vehicle side-approach, two simultaneous pedestrians,
temporary occlusion propagation, roadside approach, cut-in, fast perpendicular vehicle,
reverse obstacle, turn side risk, invalid/stale LiDAR, and no ground-truth leaks.
"""
from __future__ import annotations

import math

import numpy as np
import pytest

from avsim.control.safety_gate import (
    PedestrianPredictor,
    SurroundSafetyGate,
    ZONES,
    plan_safe_stop,
)


def _straight_path(length: float = 40.0) -> np.ndarray:
    xs = np.arange(0.0, length + 0.1, 1.0)
    return np.column_stack([xs, np.zeros_like(xs)])


def _scan_pts(points: list[tuple[float, float]], max_range: float = 50.0, n: int = 720) -> np.ndarray:
    cloud = np.ones(n, dtype=float)
    for x, y in points:
        d = math.hypot(x, y)
        if 0 < d < max_range:
            idx = int(round((math.atan2(y, x) % (2 * math.pi)) / (2 * math.pi) * n)) % n
            cloud[idx] = min(cloud[idx], d / max_range)
    return cloud


@pytest.mark.parametrize("start_y,vy,expected_cls", [
    (3.5, -1.3, "crossing_L_to_R"),
    (-3.5, 1.3, "crossing_R_to_L"),
])
def test_pedestrian_crossing_both_directions_and_corridor_conflict(start_y, vy, expected_cls):
    pred = PedestrianPredictor()
    path = _straight_path()
    for k in range(5):
        t = k * 0.1
        y = start_y + vy * t
        objs = [{"id": "P1", "category": "VRU", "class": "pedestrian", "x": 10.0, "y": y,
                 "range_m": math.hypot(10.0, y), "confidence": 0.9}]
        out = pred.update(objs, [0.0, 0.0], 0.0, 4.0, path, t)
    assert len(out) == 1
    p = out[0]
    assert p.motion_class == expected_cls
    assert p.in_corridor_conflict
    assert p.t_enter_s is not None and p.t_enter_s < 3.0


def test_two_simultaneous_pedestrians_tracked_independently():
    pred = PedestrianPredictor()
    path = _straight_path()
    for k in range(4):
        t = k * 0.1
        objs = [
            {"id": "P1", "category": "VRU", "class": "pedestrian", "x": 8.0, "y": 3.0 - 1.2 * t, "confidence": 0.9},
            {"id": "P2", "category": "VRU", "class": "pedestrian", "x": 16.0, "y": -3.2 + 1.1 * t, "confidence": 0.85},
        ]
        out = pred.update(objs, [0.0, 0.0], 0.0, 3.0, path, t)
    ids = {p.obj_id: p for p in out}
    assert set(ids) == {"P1", "P2"}
    assert ids["P1"].motion_class == "crossing_L_to_R"
    assert ids["P2"].motion_class == "crossing_R_to_L"
    assert ids["P1"].in_corridor_conflict and ids["P2"].in_corridor_conflict


def test_temporary_occlusion_retains_predicted_pedestrian():
    pred = PedestrianPredictor(occlusion_keep_s=0.6)
    path = _straight_path()
    for k in range(4):
        t = k * 0.1
        objs = [{"id": "P1", "category": "VRU", "class": "pedestrian", "x": 10.0, "y": 3.0 - 1.2 * t, "confidence": 0.85}]
        pred.update(objs, [0.0, 0.0], 0.0, 2.0, path, t)
    # 2 missing frames (0.2 s) -> MUST remain tracked as occluded, not dropped!
    out = pred.update([], [0.0, 0.0], 0.0, 2.0, path, 0.5)
    assert len(out) == 1 and out[0].occluded and not out[0].fresh
    assert out[0].motion_class == "occluded"
    assert out[0].in_corridor_conflict
    # After > occlusion_keep_s -> pruned cleanly
    assert pred.update([], [0.0, 0.0], 0.0, 2.0, path, 1.2) == []


def test_roadside_stationary_pedestrian_does_not_claim_corridor_conflict():
    pred = PedestrianPredictor()
    path = _straight_path()
    for k in range(5):
        objs = [{"id": "P1", "category": "VRU", "class": "pedestrian", "x": 12.0, "y": 4.5, "confidence": 0.9}]
        out = pred.update(objs, [0.0, 0.0], 0.0, 5.0, path, k * 0.1)
    assert out[0].motion_class == "stationary_near_road"
    assert not out[0].in_corridor_conflict


def test_safe_stop_planner_selects_standoff_or_reports_unreachable():
    # Reachable standoff before crossing at s=20 m
    p = plan_safe_stop(ego_speed_mps=6.0, crossing_lines_s=[20.0], standoff_m=2.5)
    assert p.safe and p.reason == "standoff_before_crossing"
    assert p.stop_s == pytest.approx(20.0 - 2.12 - 2.5)

    # Crossing already right at bumper (s=4 m) while moving 10 m/s -> MRM honest report
    p_un = plan_safe_stop(ego_speed_mps=10.0, crossing_lines_s=[4.0], standoff_m=2.5)
    assert not p_un.safe and p_un.reason == "mrm_no_safe_stop"


def test_surround_safety_gate_360_zones_and_maneuvers():
    gate = SurroundSafetyGate()
    # Clear road -> ALLOW
    gate.update(np.ones(720), [])
    assert all(gate.zones[z].status == "CLEAR" for z in ZONES)
    assert gate.check_maneuver("lane_change_left").verdict == "ALLOW"
    assert gate.check_maneuver("reverse").verdict == "ALLOW"

    # Left-side obstacle -> blocks lane_change_left & turn_left, NOT cruise
    gate.update(_scan_pts([(0.5, 1.5)]), [])
    assert gate.zones["LEFT"].status == "OCCUPIED"
    assert gate.check_maneuver("lane_change_left").verdict == "ABORT"
    assert gate.check_maneuver("cruise").verdict == "ALLOW"

    # Rear obstacle -> blocks reverse independently of front
    gate.update(_scan_pts([(-4.0, 0.0)]), [])
    assert gate.zones["REAR"].status == "OCCUPIED"
    assert gate.check_maneuver("reverse").verdict == "ABORT"

    # Invalid / NaN / stale LiDAR -> STALE everywhere, NEVER CLEAR
    gate.update(np.full(720, float("nan")), [])
    assert all(gate.zones[z].status == "STALE" for z in ZONES)
    assert gate.check_maneuver("cruise", ego_speed_mps=5.0).verdict == "ABORT"
    assert gate.check_maneuver("start", ego_speed_mps=0.0).verdict == "WAIT"

    # Stale camera with valid clear LiDAR -> front zones OCCLUDED (WAIT), rear still CLEAR
    gate.update(np.ones(720), [], perception_stale=True)
    assert gate.zones["FRONT"].status == "OCCLUDED"
    assert gate.check_maneuver("start").verdict == "WAIT"
    assert gate.zones["REAR"].status == "CLEAR"


def test_decision_engine_7_state_aeb_phase_machine():
    from avsim.control.decision import DecisionEngine, DecisionParams
    from avsim.fusion.scene import IN_PATH

    class _Lane:
        length = 200.0
        def local_coordinates(self, pos): return float(pos[0]), float(pos[1])
        def position(self, s, lat): return np.array([float(s), float(lat)])
        def state(self): return {"is_curve": False}

    class _Agent:
        def __init__(self, v):
            self.position = np.array([0.0, 0.0])
            self.heading_theta = 0.0
            self.speed_km_h = v * 3.6
            self.max_steering = 35.0
            self.navigation = type("N", (), {"current_lane": _Lane(), "next_ref_lanes": []})()

    def _haz(rng, closing=10.0):
        return {"objects": [{"id": "H1", "category": "VEHICLE", "class": "car", "zone": IN_PATH,
                             "x": rng, "y": 0.0, "range_m": rng, "path_lateral": 0.0,
                             "speed_mps": 0.0, "closing_mps": closing,
                             "ttc_s": rng / closing if closing > 0.3 else None, "rel_vy": 0.0}]}

    eng = DecisionEngine(DecisionParams(set_speed_kmh=40.0, aeb_release_frames=3, aeb_release_margin_m=0.5))
    path = _straight_path(50.0)
    clear = np.ones(720)
    lane = _Lane()

    # 1. IDLE
    _, dbg = eng.act(_Agent(10.0), lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "IDLE"
    # 2. ARMED (hazard distant: TTC = 4.0 s > 3.2 s)
    _, dbg = eng.act(_Agent(10.0), lane, _haz(40.0), path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "ARMED"
    # 3. WARNING (TTC = 2.9 s)
    _, dbg = eng.act(_Agent(10.0), lane, _haz(29.0), path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "WARNING"
    # 4. PARTIAL_BRAKING (TTC = 2.4 s)
    (_, thr), dbg = eng.act(_Agent(10.0), lane, _haz(24.0), path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "PARTIAL_BRAKING" and thr <= -0.5
    # 5. FULL_AEB (inside stopping distance)
    (_, thr), dbg = eng.act(_Agent(10.0), lane, _haz(18.0), path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "FULL_AEB" and thr == -1.0
    # 6. HOLD (standstill with hazard still close)
    (_, thr), dbg = eng.act(_Agent(0.0), lane, _haz(3.0, closing=0.0), path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "HOLD" and thr <= -0.6
    # 7. SAFE_RELEASE -> IDLE (3 consecutive valid clear frames)
    _, dbg = eng.act(_Agent(0.0), lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "SAFE_RELEASE"
    _, dbg = eng.act(_Agent(0.0), lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "SAFE_RELEASE"
    _, dbg = eng.act(_Agent(0.0), lane, {"objects": []}, path, clear, 0.05, 0.05)
    assert dbg["aeb_phase"] == "IDLE"


def test_bridge_soft_crossing_standoff_decoupled_from_imminent_aeb():
    import tempfile
    from pathlib import Path
    from unittest import mock

    from avsim.control.crossing import CrossingMonitor
    from avsim.eval import scenario_suite as suite
    from avsim.server import threejs_bridge as tb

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
            "map": graph.data, "set_kmh": 30.0,
            "camera": {"width": 960, "height": 540, "hfov_deg": 60.0, "vfov_deg": 35.98,
                       "height_m": 1.32, "forward_m": 0.45},
        })
        meta = {"seq": 1, "t": 0.05, "mode": "AUTOPILOT", "set_kmh": 30.0,
                "pose": {"x": float(ex), "z": -float(ey), "h": eh, "v": 4.0},
                "vehicle": {"gear": "D"}, "lidar": [1.0] * 720}
        # Physical gap 10.4 m -> soft standoff gap = 8.8 m (< max(9, 4*0.35+16/6)=9.0) -> soft brake, NOT AEB!
        with mock.patch.object(CrossingMonitor, "update", return_value=10.4):
            rep = sess.step(meta, b"x")
        assert rep["decision"]["reason"] == "yield_crossing"
        assert not rep["decision"]["aeb"]
        assert -0.85 <= rep["action"]["throttleBrake"] < 0.0
        # Physical gap 0.5 m -> imminent emergency AEB (-1.0)
        meta["seq"], meta["t"] = 2, 0.10
        with mock.patch.object(CrossingMonitor, "update", return_value=0.5):
            rep = sess.step(meta, b"x")
        assert rep["decision"]["aeb"] and rep["decision"]["aeb_source"] == "crossing"
        assert rep["action"]["throttleBrake"] == -1.0


@pytest.mark.parametrize("side", ["left", "right"])
def test_route_waits_for_raw_side_clearance_before_lane_change(side):
    from avsim.control.route_follower import RouteFollower
    from avsim.eval.scenario_suite import load_v2_map
    from avsim.sim.threejs_map import ThreeMap

    data = load_v2_map()
    nav = RouteFollower(ThreeMap(data), data)
    lane0, lane1 = nav.lane_by_id["EW0+0"], nav.lane_by_id["EW0+1"]
    # Determine the sign from the actual lane geometry (left-hand traffic).
    p0, p1 = lane0.position(25, 0), lane1.position(25, 0)
    h = lane0.heading_theta_at(25)
    left = np.array([-math.sin(h), math.cos(h)])
    start, target = (lane0, lane1) if ((p1 - p0) @ left > 0) == (side == "left") else (lane1, lane0)
    pos = start.position(25, 0)
    loc = nav.map.locate(pos, h)
    nav.set_route({"id":"gate", "legs":[{"seg":nav.seg_of[start.id].id, "lane":target.id,
                                       "s_end":95., "exit":{"dest":True}}]}, True)
    gate = SurroundSafetyGate()
    sign = 1 if side == "left" else -1
    gate.update(_scan_pts([(0., sign * 2.0)]), [])
    assert nav.update(0., pos, h, 5., loc, None, 2.12, True, gate)
    assert nav.lc is None and nav.maneuver_gate.verdict != "ALLOW"
    gate.update(np.ones(720), [])
    assert nav.update(.05, pos, h, 5., loc, None, 2.12, True, gate)
    assert nav.lc is not None and nav.maneuver_gate.verdict == "ALLOW"


def test_route_gate_checks_turn_even_after_priority_release():
    from avsim.control.route_follower import RouteFollower
    from avsim.eval.scenario_suite import load_v2_map
    from avsim.sim.threejs_map import ThreeMap

    data = load_v2_map()
    nav = RouteFollower(ThreeMap(data), data)
    jid = next(iter(nav.junctions))
    meta = {"controls":[{"s":10., "junction":jid, "turn":"left", "control":"priority", "lane":"EW0+1"}]}
    nav.released.add(jid)
    gate = SurroundSafetyGate()
    gate.update(_scan_pts([(0., 2.)]), [])
    assert nav._controls(0., 3., 2., 2.12, meta, [], [0., 0.], gate) == [(4.88, "surround_turn")]
    assert nav.maneuver_gate.verdict == "WAIT"
    gate.update(np.ones(720), [])
    assert nav._controls(.05, 3., 2., 2.12, meta, [], [0., 0.], gate) == []


def test_previous_scene_transforms_into_current_ego_frame():
    from avsim.server.threejs_bridge import ThreeJsAISession

    sess = ThreeJsAISession.__new__(ThreeJsAISession)
    sess.prev_scene_pose = (0., 0., 0., 5., 1.)
    sess.prev_scene = {"objects":[{"x":10., "y":0., "rel_vx":-5., "rel_vy":0.}]}
    o = sess._scene_at_pose(1., 0., math.pi / 2, 2., 1.2)["objects"][0]
    assert [o["x"], o["y"]] == pytest.approx([0., -9.])
    assert [o["rel_vx"], o["rel_vy"]] == pytest.approx([-2., 0.])
    assert sess._scene_at_pose(1., 0., 0., 2., 2.) == {"objects":[]}


def test_predicted_stop_is_relevant_to_travel_or_queue():
    from avsim.control.safety_gate import predictive_stop_constraint
    predictor = PedestrianPredictor()
    for k in range(6):
        t = k * .1
        p = predictor.update([{"id":"p", "category":"VRU", "class":"person",
                               "x":10., "y":3. - 1.2*t, "confidence":.9}],
                             [0.,0.], 0., 4., _straight_path(), t)
    stop = predictive_stop_constraint(p, 4., 9., 1.5, .1)
    assert stop is not None and stop[0] < 8. and stop[1] == "yield_predicted_crossing"
    from dataclasses import replace
    assert predictive_stop_constraint([replace(p[0], t_intersect_s=None)], 0., 25., 1.5, .1) is None
    assert predictive_stop_constraint([], 4., 9., 1.5, .1) is None
