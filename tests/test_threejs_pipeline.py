"""End-to-end checks for the Three.js sensor protocol and the real detector."""
import json
import struct
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient

from avsim.control.signal_planner import SignalPlanner
from avsim.control.route_follower import RouteFollower
from avsim.control.safety_gate import SurroundSafetyGate
from avsim.eval import scenario_suite as suite
from avsim.server import threejs_bridge as bridge
from avsim.sim.threejs_map import ThreeMap


@pytest.fixture
def passing_road():
    lanes = [dict(id=lane, kind="straight", start=[0., y], heading=0., length=300., width=3.5)
             for lane, y in (("left", 5.25), ("right", 1.75))]
    data = {"version": 2, "segments": [{"id": "road", "lanes": lanes, "controls": [], "speed_kmh": 50}]}
    route = {"id": "destination", "legs": [{"seg": "road", "lane": "left", "s_end": 270., "exit": {"dest": True}}]}
    return data, route


def test_overtake_requires_observed_maneuver_and_return_gap(passing_road):
    from test_side_lane import CAR, scan

    data, route = passing_road
    city = ThreeMap(data)
    nav = RouteFollower(city, data)
    nav.set_route(route, True)
    gate = SurroundSafetyGate()
    empty = np.ones(720)
    gate.update(empty, [])
    lead = {"x": 16., "y": 0., "category": "VEHICLE", "rel_vx": -5.5, "rel_vy": 0.}
    oncoming = {"x": 43., "y": -3.5, "category": "VEHICLE", "rel_vx": -19., "rel_vy": 0.}

    def step(t, x, y, cloud, objects=(), speed=5.5):
        pos = np.array([x, y])
        return nav.update(t, pos, 0., speed, city.locate(pos, 0.), {"objects": objects}, 2.12, True,
                          safety_gate=gate, passing_scan=cloud, cruise_speed_mps=14.)

    for cloud, objects, speed in (
        (None, [lead], 5.5),
        (empty, [dict(lead, rel_vx=-10.)], 10.),
        (empty, [lead, oncoming], 5.5),
        (scan(25., 5.25, 0., [(64., 1.75, np.pi, CAR)]), [lead], 5.5),
        (scan(25., 5.25, 0., [(36., 5.25, 0., CAR)]), [lead], 5.5),
    ):
        step(0., 25., 5.25, cloud, objects, speed)
        assert nav.status()["overtake"] is None
    step(.1, 25., 5.25, empty, [lead])
    assert nav.status()["overtake"] == "right"
    step(.15, 25., 5.25, scan(25., 5.25, 0., [(64., 1.75, np.pi, CAR)]), [lead])
    assert nav.status()["overtake"] is None
    step(.2, 25., 5.25, empty, [lead])
    assert nav.status()["overtake"] == "right"
    step(4., 51., 1.75, empty, [{"x": -4., "y": 3.5, "category": "VEHICLE"}])
    assert nav.status()["overtake"] == "passing"
    step(4.1, 51., 1.75, empty)
    assert nav.status()["overtake"] == "left"
    step(9., 72., 5.25, empty)
    assert nav.status()["overtake"] is None
    assert nav.route_id == "destination" and nav.legs == route["legs"]


def test_autopilot_follows_when_return_gap_is_beyond_lidar(sensors, passing_road, monkeypatch):
    from test_side_lane import CAR, detection, scan

    hello, meta, jpeg = sensors
    data, route = passing_road
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(dict(hello, map=data))
    x, y, h, v, steer, acc, gear = 25., 5.25, 0., 9., 0., 0., "D"
    states = set()
    try:
        for tick in range(320):
            t = tick * .05
            leader = (48. + 5. * t, 5.25, 0., CAR)
            det = detection(x, y, h, leader, 1)
            session.perception.next_dets = [det] if det else []
            response = session.step(dict(meta, seq=tick + 1, t=t, set_kmh=70, cmd={"route": route},
                                         pose=dict(x=x, z=-y, h=h, v=v, steer=steer),
                                         lidar=scan(x, y, h, [leader]).tolist()), jpeg)
            assert response["set_kmh"] == 50
            states.add(response["nav"]["overtake"])
            action = response["action"]
            x, y, h, v, steer, acc, gear = suite.advance_ego(x, y, h, v, steer, acc, gear, action["gear"],
                                                               action["steer"], action["throttleBrake"])
            assert abs(x - leader[0]) > 4.6 or abs(y - leader[1]) > 1.9
        assert states == {None}
        assert abs(y - 5.25) < .5 and 3.5 < v < 6.5
    finally:
        session.close()


def test_autopilot_cruise_respects_lidar_stopping_horizon(sensors, passing_road, monkeypatch):
    hello, meta, jpeg = sensors
    data, route = passing_road
    data["segments"][0]["speed_kmh"] = 180
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(dict(hello, map=data))
    packet = dict(meta, set_kmh=180, cmd={"route": route}, pose=dict(x=25., z=-5.25, h=0., v=5.))
    try:
        clear = session.step(packet, jpeg)
        assert session.set_kmh == clear["set_kmh"] == 150
        assert 47. <= clear["visible_path_m"] <= 50.
        assert clear["decision"]["reason"] == "lidar_visibility"
        target = clear["decision"]["target_kmh"] / 3.6
        p = session.decision.p
        required = target * p.stop_lag_s + target ** 2 / (2 * p.stop_decel_mps2)
        assert target > 10. and required + bridge.FRONT_M + p.stop_margin_m <= clear["visible_path_m"] + .1
        session.seg_speed["road"] = 50
        nearer = [1.] * 720
        nearer[0] = .4
        obstructed = session.step(dict(packet, seq=2, t=.1, lidar=nearer), jpeg)
        assert session.set_kmh == 150 and obstructed["set_kmh"] == 50
        assert obstructed["visible_path_m"] < 20.
        assert obstructed["decision"]["target_kmh"] < clear["decision"]["target_kmh"]
        session.seg_speed["road"] = 180
        wet = session.step(dict(packet, seq=3, t=.15, vehicle={"gear": "D", "wetness": 1.}), jpeg)
        assert wet["visible_path_m"] == clear["visible_path_m"]
        assert wet["decision"]["target_kmh"] < clear["decision"]["target_kmh"]
    finally:
        session.close()


@pytest.fixture
def sensors(monkeypatch, tmp_path):
    monkeypatch.setattr(bridge, "RECORDINGS_DIR", tmp_path)
    graph = suite.CityGraph(suite.load_v2_map())
    spec = suite.generate_scenarios(graph, n_runs=5)[0]
    lane = graph.lanes[spec.start_lane]
    x, y = lane.position(spec.start_s, 0)
    hello = dict(type="hello", map=graph.data, camera=dict(
        width=960, height=540, hfov_deg=60, vfov_deg=35.98, height_m=1.32, forward_m=0.45))
    meta = dict(seq=1, t=0.05, mode="AUTOPILOT", lidar=[1.] * 720,
                pose=dict(x=float(x), z=-float(y), h=float(lane.heading_theta_at(spec.start_s)), v=5.))
    image = Path(__file__).resolve().parents[1] / "docs/feasibility/sim_frame_fpv_960x540.png"
    jpeg = cv2.imencode(".jpg", cv2.imread(str(image)))[1].tobytes()
    return hello, meta, jpeg


def test_yolo_websocket_reset_and_raw_lidar_brake(sensors):
    from avsim.server.app import app

    hello, meta, jpeg = sensors
    with TestClient(app).websocket_connect("/ws/three") as ws:
        ws.send_json(hello)
        assert ws.receive_json()["state"] == "loading"
        ready = ws.receive_json()
        print(ready)
        assert ready["state"] == "ready" and ready["model"] == "coco"

        def packet(frame):
            data = json.dumps(meta).encode()
            ws.send_bytes(struct.pack("<I", len(data)) + data + frame)
            return ws.receive_json()

        ws.send_bytes(b"x")
        assert ws.receive_json()["type"] == "error"
        assert packet(b"broken")["type"] == "error"
        for run in range(2):
            if run:
                ws.send_json({"type": "reset"})
            for seq in range(1, 61):
                meta.update(seq=seq, t=seq * 0.05)
                reply = packet(jpeg)
                assert reply["type"] == "ai", reply
                if reply["raw"]:
                    break
            assert reply["raw"] and 0 < reply["det_seq"] <= seq
            assert any(obj["track_id"] is not None for obj in reply["raw"])
            print("detections", len(reply["raw"]), reply["perception"])
        meta["lidar"][0] = 0.06
        meta.update(seq=seq + 1, t=(seq + 1) * 0.05)
        reply = packet(jpeg)
        assert reply["decision"]["aeb"]
        assert reply["action"]["throttleBrake"] == -1


def test_lost_perception_stops_in_lane_and_recovery(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    worker = suite._StubPerception(960, 540)
    monkeypatch.setattr(bridge, "PerceptionClient", lambda *a, **kw: worker)
    monkeypatch.setattr(worker, "status", lambda seq: {"alive": False})
    session = bridge.ThreeJsAISession(hello)
    with pytest.raises(ValueError, match="LiDAR"):
        session.step(dict(meta, lidar=[float("nan")] * 720), jpeg)
    assert not worker.pending
    for recovery in (False, True):
        if recovery:
            session.recovery.state = "planning"
        reply = session.step(dict(meta, seq=1 + int(recovery)), jpeg)
        assert not reply["can_engage"]
        assert reply["decision"]["state"] == "MINIMAL_RISK_STOP"
        assert reply["action"]["throttleBrake"] < 0
    session.reset()
    assert not session.recovery.active and session.prev_mode == "MANUAL"


def test_signal_needs_distinct_frames_for_each_stop(monkeypatch):
    planner = SignalPlanner()
    monkeypatch.setattr(planner, "_frame_state", lambda *args: ("green", []))
    seg = SimpleNamespace(id="a", stops=[dict(s=25, heads=[[25, 0, 4]])])

    def vote(t, frame):
        return planner.update(t, None, [], None, seg, 0, [0, 0], 0, 5, 2, frame_id=frame)["decision"]

    assert [vote(t, 1) for t in (0, .05, .1)] == ["STOP"] * 3
    assert vote(.15, 2) == "STOP"
    assert vote(.2, 3) == "GO"
    seg.id = "b"
    assert vote(.25, 4) == "STOP"


def test_autopilot_stops_when_no_map_path_is_available(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    try:
        meta["pose"].update(x=100000., z=100000.)
        meta["driver"] = {"steer_cmd": .25}
        reply = session.step(meta, jpeg)
        assert not reply["can_engage"]
        assert reply["decision"]["reason"] == "localization_lost"
        assert reply["action"] == {"steer": .25, "throttleBrake": -1., "gear": "D"}
    finally:
        session.close()


def test_normalized_steering_and_shift_interlock():
    result = suite.advance_ego(0, 0, 0, 5., 0., 0., "D", "R", .2, 0.)
    assert result[-1] == "D"
    assert result[4] == pytest.approx(.2 * .61 * (1 - .85 ** 3))


def test_recovery_honors_stop_and_rejects_replayed_packets(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    worker = suite._StubPerception(960, 540)
    monkeypatch.setattr(bridge, "PerceptionClient", lambda *a, **kw: worker)
    session = bridge.ThreeJsAISession(hello)
    session.recovery.state = "planning"
    reply = session.step(dict(meta, cmd={"stop": True}, vehicle={"gear": "R"}), jpeg)
    assert reply["decision"]["reason"] == "controlled_stop"
    assert reply["action"]["gear"] == "R" and reply["action"]["throttleBrake"] < 0
    with pytest.raises(ValueError, match="out-of-order"):
        session.step(meta, jpeg)
    session.reset()
    assert session.step(meta, jpeg)["can_engage"]


def test_late_result_from_previous_drive_is_ignored():
    import queue
    from avsim.perception.client import PerceptionClient

    client = PerceptionClient.__new__(PerceptionClient)
    client.out_q = queue.Queue()
    client.ring = SimpleNamespace(generation=1)
    client.latest = None
    client.out_q.put(dict(type="detections", generation=0, frame_id=1))
    assert client.poll() is None


@pytest.mark.parametrize("speed", [0., -2.])
def test_recovery_cannot_reverse_into_obstacle(sensors, monkeypatch, speed):
    hello, meta, jpeg = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    session.recovery.state = "planning"
    monkeypatch.setattr(session.recovery, "step", lambda *args: (
        {"gear": "R", "steer": 0., "throttleBrake": .5}, {"state": "planning", "reason": "reverse"}))
    meta["pose"]["v"] = speed
    meta["vehicle"] = {"gear": "R"}
    meta["lidar"][360] = 2.45 / 50.
    reply = session.step(meta, jpeg)
    assert reply["rear"]["brake"]
    assert reply["action"]["throttleBrake"] == -1
    assert reply["decision"]["aeb_source"] == "rear_lidar"


@pytest.mark.parametrize("mode", ["AUTOPILOT", "MANUAL"])
def test_crossing_brakes_with_empty_camera_predictions(sensors, monkeypatch, mode):
    hello, meta, jpeg = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    monkeypatch.setattr(session.crossing, "update", lambda *args: .5)
    reply = session.step(dict(meta, mode=mode), jpeg)
    if mode == "MANUAL":
        assert reply["manual_aeb"]
    else:
        assert reply["decision"]["aeb"]
        assert reply["decision"]["aeb_source"] == "crossing"
        assert reply["action"]["throttleBrake"] == -1.


def test_manual_lidar_clearance_only(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    monkeypatch.setattr(session.crossing, "update", lambda *args: None)
    meta.update(mode="MANUAL", pose={**meta["pose"], "v": 0.}, vehicle={"gear": "D"})
    for seq, gap, active in [(1, .31, False), (2, .15, True), (3, 4., False)]:
        lidar = [1.] * 720
        lidar[0] = (2.12 + gap) / 50.
        reply = session.step(dict(meta, seq=seq, t=seq * .1, lidar=lidar), jpeg)
        assert reply["manual_aeb"] is active


def test_roundabout_cold_start_then_autopilot(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    for c in session.nav.conns.values():
        if session.nav.junctions[c["junction"]]["type"] != "roundabout":
            continue
        poly = session.nav.connector_lanes[c["id"]]
        station = poly.length * .5
        pos, h = poly.position(station, 0.), poly.heading_theta_at(station)
        if session.map.nearest(pos) is None:
            break
    else:
        pytest.fail("no roundabout pose outside straight-lane localisation")
    meta.update(pose=dict(x=float(pos[0]), z=-float(pos[1]), h=float(h), v=0.), vehicle={"gear": "D"})
    manual = session.step(dict(meta, mode="MANUAL"), jpeg)
    assert manual["lane_ok"] and manual["can_engage"]
    auto = session.step(dict(meta, seq=2, t=.15, mode="AUTOPILOT"), jpeg)
    assert auto["action"] is not None and auto["lane_ok"]
    assert not auto["recovery"]["active"]
    assert session.nav.on_conn is not None
 
def test_roundabout_roi_does_not_turn_island_into_traffic(sensors, monkeypatch):
    import numpy as np
    hello, _, _ = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    j = session.map._roundabouts[0]
    cx, cy = j["centre"]
    scan = np.ones(720)
    # Ego on the ring, ray zero points radially inward, hits the island.
    scan[0] = (16.5 - j["ring"]["island"]) / 50.
    scan[180] = 2. / 50.
    masked = session._lidar_roi(scan, cx + 16.5, -cy, np.pi)
    assert masked[0] == 1.
    assert masked[180] == scan[180]
    assert scan[0] < 1.
    session.close()

def test_camera_fusion_counts_matched_empty_and_late_frames(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    monkeypatch.setenv("AVSIM_THREE_DETECTION_WAIT_MS", "0")
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    try:
        worker = session.perception
        matched = session.step(meta, jpeg)["camera_fusion"]
        assert matched["frame"] == "matched" and matched["used_for_scene"]
        assert matched["detections"] == 0
        assert matched["plans"] == {"total": 1, "matched_frames": 1, "with_detections": 0}

        worker.next_dets = [{"class": "car", "category": "VEHICLE", "bbox": [430., 250., 530., 350.],
                             "confidence": .9, "track_id": 1}]
        matched = session.step(dict(meta, seq=2, t=.1), jpeg)["camera_fusion"]
        assert matched["detections"] == 1
        assert matched["plans"]["with_detections"] == 1

        monkeypatch.setattr(worker, "poll", lambda **kwargs: worker.last_out)
        late = session.step(dict(meta, seq=3, t=.15), jpeg)["camera_fusion"]
        assert late["frame"] == "older" and not late["used_for_scene"]
        assert late["detections"] == 0
        assert late["plans"] == {"total": 3, "matched_frames": 2, "with_detections": 1}

        unavailable = session.step(dict(meta, seq=4, t=2.), jpeg)["camera_fusion"]
        assert unavailable["frame"] == "unavailable"
        assert unavailable["plans"]["with_detections"] == 1
        session.reset()
        reset = session.step(meta, jpeg)["camera_fusion"]
        assert reset["plans"] == {"total": 1, "matched_frames": 0, "with_detections": 0}
    finally:
        session.close()

def test_junction_rechecks_current_lidar_after_stop_release(sensors, monkeypatch):
    from avsim.control.route_follower import STOP_WAIT_S

    hello, _, _ = sensors
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    try:
        nav = session.nav
        jid, junction = next((jid, j) for jid, j in nav.junctions.items() if j["type"] != "roundabout")
        centre = np.asarray(junction["centre"])
        crossing_bus = centre + np.array([[0., -.2], [0., .2]])
        meta = {"controls": [{"s": 20., "junction": jid, "control": "stop", "turn": "straight"}]}
        empty = np.empty((0, 2))

        def stops(t, points):
            return nav._controls(t, 17.5, 0., 2.12, meta, [], centre, junction_points=points)

        assert stops(0., crossing_bus)[0][1] == "junction_busy"
        assert stops(STOP_WAIT_S / 2, empty)[0][1] == "stop_sign"
        assert stops(STOP_WAIT_S + .01, empty) == []
        assert jid in nav.released
        assert stops(STOP_WAIT_S + .02, crossing_bus)[0][1] == "junction_busy"
        assert stops(STOP_WAIT_S + .03, empty) == []
    finally:
        session.close()


def test_near_lidar_hazard_shortens_camera_wait_only_with_recent_perception(sensors, monkeypatch):
    hello, meta, jpeg = sensors
    monkeypatch.setenv("AVSIM_THREE_DETECTION_WAIT_MS", "75")
    monkeypatch.setattr(bridge, "PerceptionClient", suite._StubPerception)
    session = bridge.ThreeJsAISession(hello)
    try:
        near = [1.] * 720
        near[0] = .07
        first = session.step(dict(meta, lidar=near), jpeg)
        assert first["camera_fusion"]["wait_budget_ms"] == 75
        previous = session.perception.last_out
        with monkeypatch.context() as delayed:
            delayed.setattr(session.perception, "poll", lambda block_s=0.: previous)
            urgent = session.step(dict(meta, seq=2, t=.1, lidar=near), jpeg)
        assert urgent["camera_fusion"]["wait_budget_ms"] == 25
        assert urgent["camera_fusion"]["frame"] == "older"
        assert urgent["decision"]["aeb"]
        clear = session.step(dict(meta, seq=3, t=.15), jpeg)
        assert clear["camera_fusion"]["wait_budget_ms"] == 75
    finally:
        session.close()
