"""End-to-end checks for the Three.js sensor protocol and the real detector."""
import json
import struct
from pathlib import Path
from types import SimpleNamespace

import cv2
import pytest
from fastapi.testclient import TestClient

from avsim.control.signal_planner import SignalPlanner
from avsim.eval import scenario_suite as suite
from avsim.server import threejs_bridge as bridge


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
