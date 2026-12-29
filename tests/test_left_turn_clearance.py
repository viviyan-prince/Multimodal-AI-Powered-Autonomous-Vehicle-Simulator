"""Closed-loop kerb regressions on the same lane graph used by the Three.js browser."""
import json
import math
from pathlib import Path
import subprocess

import numpy as np
import pytest

from avsim.control.route_follower import RouteFollower
from avsim.eval.scenario_suite import advance_ego, load_v2_map
from avsim.fusion.path import planned_lane_path
from avsim.server.threejs_bridge import make_decision
from avsim.sim.lanes import LaneGeometry
from avsim.sim.threejs_map import ThreeMap, Navigation, EgoAgent


def planner():
    data = load_v2_map()
    return RouteFollower(ThreeMap(data), data)


def clearance(junction, x, y, h):
    """Sample the road strips and roundabout around the car, in metres."""
    cx, cy = junction["centre"]
    hx, hy = junction["half"]
    co, si = math.cos(h), math.sin(h)
    def sample(a, b):
        dx, dy = x - cx + a * co - b * si, y - cy + a * si + b * co
        road = max(hx - abs(dx), hy - abs(dy))
        ring = junction.get("ring")
        if ring:
            r = math.hypot(dx, dy)
            road = min(r - ring["island"], max(road, ring["radius"] + ring["width"] / 2 - r))
        return road

    return min(sample(a, b) for a in (-2.12, -1.06, 0, 1.06, 2.12) for b in (-.89, .89))


def drive(nav, c, speed=40, period=2, delay=1, offset=0.0, browser=None, set_speed=40, live_path=False):
    nav.reset()
    incoming, outgoing = nav.lane_by_id[c["from"]], nav.lane_by_id[c["to"]]
    start = c["s_from"] - 35
    x, y = incoming.position(start, offset)
    h = incoming.heading_theta_at(start)
    v, steer, acc, gear = speed / 3.6, 0., 0., "D"
    nav.set_route({"id": "test", "legs": [
        dict(seg=nav.seg_of[incoming.id].id, lane=incoming.id, s_end=c["s_from"], exit={"conn": c["id"]}),
        dict(seg=nav.seg_of[outgoing.id].id, lane=outgoing.id, s_end=c["s_to"] + 25, exit={"dest": True}),
    ]}, True)
    ctrl = make_decision(set_speed)
    margin = math.inf
    cmd = pending = (0., 0.)
    for tick in range(1100 if live_path else 500):
        if tick % period == 0:
            loc = nav.map.locate((x, y), h)
            route = nav.update(tick * .05, (x, y), h, v, loc, None, 2.12, True)
            assert route, (c["id"], nav.status())
            seg, lane, _ = route
            agent = EgoAgent(x, -y, h, v, Navigation(seg, lane), math.degrees(.61), 2.64)
            lg = LaneGeometry(agent)
            path = planned_lane_path(lg, max(50, 3 * v), step=1.0) if live_path else planned_lane_path(lg, max(20, 3 * v))
            if live_path and len(path) > 1:
                stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
                blend = np.clip(1. - stations / 10., 0., 1.)
                path = path - (blend * blend * (3. - 2. * blend))[:, None] * path[0]
            # Unobstructed road, permission to proceed through the junction.
            pending, _ = ctrl.act(agent, lg, None, path, np.ones(720), 0, .05 * period)
        if tick % period == delay:
            cmd = pending
        if browser:
            start_pose = [x, y, h, v] if not tick else None
            x, y, h, v, steer, acc, gear, hit, _ = browser(start_pose, *cmd)
            assert not hit, (c["id"], tick, hit)
        else:
            x, y, h, v, steer, acc, gear = advance_ego(x, y, h, v, steer, acc, gear, "D", *cmd)
        margin = min(margin, clearance(nav.junctions[c["junction"]], x, y, h))
        s, lat = outgoing.local_coordinates((x, y))
        if s > c["s_to"] + 10:
            assert abs(lat) < .65, (c["id"], lat)
            return margin
    pytest.fail(f'{c["id"]} did not exit at {x:.2f}, {y:.2f}, h={h:.2f}, v={v:.2f}')


@pytest.mark.parametrize("speed,period,delay,offset", [(40, 1, 0, 0), (40, 2, 1, 0), (0, 3, 2, -.25)])
def test_marina_left(speed, period, delay, offset):
    nav = planner()
    c = nav.conns["J0_0:EW0-1>NS0+1"]
    assert drive(nav, c, speed, period, delay, offset) > .15


@pytest.fixture(scope="module")
def browser_physics(tmp_path_factory):
    root = Path(__file__).resolve().parents[1]
    esbuild = root / "web/node_modules/esbuild/bin/esbuild"
    if not esbuild.exists():
        pytest.skip("Install web dependencies for Three.js dynamics tests")
    bundle = tmp_path_factory.mktemp("physics") / "turns.mjs"
    subprocess.run(["node", str(esbuild), str(root / "tests/three_turns.ts"), "--bundle",
                    "--platform=node", "--format=esm", f"--outfile={bundle}"], check=True)
    with subprocess.Popen(["node", str(bundle)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          text=True, encoding="utf8") as proc:
        data = json.loads(proc.stdout.readline())
        assert data["connectors"] == load_v2_map()["connectors"]

        def step(*args):
            print(json.dumps(args), file=proc.stdin, flush=True)
            return json.loads(proc.stdout.readline())

        yield RouteFollower(ThreeMap(data), data), step
        proc.stdin.close()


def test_city_left_turns(browser_physics):
    nav, step = browser_physics
    errors = []
    turns = [c for c in nav.conns.values() if c["turn"] == "left"]
    assert len(turns) == 216
    for c in turns:
        try:
            margin = drive(nav, c, browser=step)
            assert margin > 0, margin
        except (AssertionError, pytest.fail.Exception) as exc:
            errors.append((c["id"], str(exc)[:110]))
    print(len(turns), "left turns,", len(errors), "failures")
    assert not errors, errors


def test_reengage_facing_kerb(browser_physics):
    _, step = browser_physics
    # Westbound just outside Marina Junction, angled towards the south pavement.
    guarded = False
    for tick in range(40):
        result = step([19, -5.5, math.pi + .38, 0] if tick == 0 else None, 0., .5)
        assert result[-2] is None
        guarded |= result[-1]
    assert guarded and abs(result[3]) < .1

@pytest.mark.parametrize("turn", ["left", "straight", "right"])
def test_roundabout_connectors_and_reengagement(turn):
    nav = planner()
    conns = [c for c in nav.conns.values() if nav.junctions[c["junction"]]["type"] == "roundabout" and c["turn"] == turn]
    assert conns
    for c in conns:
        poly = nav.connector_lanes[c["id"]]
        for frac in (.25, .5, .75):
            nav.reset()
            incoming, outgoing = nav.lane_by_id[c["from"]], nav.lane_by_id[c["to"]]
            nav.set_route({"id": "resume-test", "legs": [
                dict(seg=nav.seg_of[incoming.id].id, lane=incoming.id, s_end=c["s_from"], exit={"conn": c["id"]}),
                dict(seg=nav.seg_of[outgoing.id].id, lane=outgoing.id, s_end=c["s_to"] + 30, exit={"dest": True})]}, True)
            s = poly.length * frac
            pos, h = poly.position(s, 0), poly.heading_theta_at(s)
            assert nav.map.on_road(np.asarray([pos]), margin=0)[0], c["id"]
            assert nav.adopt_connector(pos, h, nav.map.locate(pos, h)), c["id"]
            assert nav.on_conn["id"] == c["id"]
            assert nav.update(0, pos, h, 0, nav.map.locate(pos, h), {"objects": []}, 2.12, True)


def test_roundabout_cruise_selects_connector_before_lane_end():
    nav = planner()
    c = next(c for c in nav.conns.values() if nav.junctions[c["junction"]]["type"] == "roundabout" and c["turn"] == "straight")
    lane = nav.lane_by_id[c["from"]]
    for distance in (150., 70., 5., .1):
        if lane.length < distance:
            continue
        nav.reset()
        pos = lane.position(lane.length - distance, 0)
        nav.cruise(nav.seg_of[lane.id], lane, pos, 0, True)
        assert "conn" in nav.legs[0]["exit"]
        assert nav.conns[nav.legs[0]["exit"]["conn"]]["junction"] == c["junction"]


def test_roundabout_actual_physics(browser_physics):
    nav, step = browser_physics
    for j in nav.junctions.values():
        if j["type"] != "roundabout":
            continue
        for turn in ("left", "straight", "right"):
            c = next(c for c in nav.conns.values() if c["junction"] == j["id"] and c["turn"] == turn)
            assert drive(nav, c, browser=step) > 0
 
def test_roundabout_yield_excludes_island_and_approach_queue():
    nav = planner()
    conn = next(c for c in nav.conns.values()
                if nav.junctions[c["junction"]]["type"] == "roundabout")
    j = nav.junctions[conn["junction"]]
    lane = nav.lane_by_id[conn["from"]]
    centre = np.asarray(j["centre"])
    entry = lane.position(lane.length, 0.)
    angle = math.atan2(entry[1] - centre[1], entry[0] - centre[0]) - .5
    q = {"lane": conn["from"]}
    def obj(radius, delta, speed=None):
        theta = angle + delta
        pos = centre + radius * np.array([math.cos(theta), math.sin(theta)])
        vel = None if speed is None else speed * np.array([math.sin(theta), -math.cos(theta)])
        return ({}, pos, vel)
    assert not nav._ring_busy([obj(11.5, 0.), ({}, lane.position(lane.length - 10, 0.), np.zeros(2))], j, q)
    assert not nav._ring_busy([obj(16.5, -.9, 6.)], j, q)
    assert nav._ring_busy([obj(16.5, .45, 6.)], j, q)
    assert nav._ring_busy([obj(16.5, 0., 0.)], j, q)
    assert nav._ring_busy([obj(16.5, .45)], j, q)


def test_all_roundabout_entries_live_path(browser_physics):
    nav, step = browser_physics
    errors = []
    for c in nav.conns.values():
        if nav.junctions[c["junction"]]["type"] != "roundabout":
            continue
        try:
            drive(nav, c, speed=30, offset=.42, browser=step, set_speed=105, live_path=True)
        except (AssertionError, pytest.fail.Exception) as exc:
            errors.append((c["id"], str(exc)[:150]))
    assert not errors, errors
