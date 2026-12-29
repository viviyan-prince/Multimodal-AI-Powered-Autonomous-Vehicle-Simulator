"""Sanity and coverage tests for the Phase 0 evaluation suite."""
from __future__ import annotations

import numpy as np

from avsim.eval.scenario_suite import (
    Actor,
    CityGraph,
    EGO_LENGTH,
    WorldSim,
    _swept_path_hazard_dist,
    generate_scenarios,
    load_v2_map,
    run_scenario,
)


def test_suite_covers_all_segments_junctions_and_directions():
    graph = CityGraph(load_v2_map())
    specs = generate_scenarios(graph, n_runs=220, seed_offset=0)
    assert len(specs) == 220

    segs = {s for sp in specs for s in sp.segments_touched}
    assert len(segs) == len(graph.all_seg_ids), f"missing={set(graph.all_seg_ids) - segs}"

    jns = {j for sp in specs for j in sp.junction_types}
    assert {"signal", "stop", "give_way", "roundabout", "priority"}.issubset(jns)

    dirs = {d for sp in specs for d in sp.directions}
    assert {"E", "W", "N", "S", "CURVE"}.issubset(dirs)


def test_swept_path_gt_distinguishes_off_path_wall_from_in_path_vehicle():
    graph = CityGraph(load_v2_map())
    spec = generate_scenarios(graph, n_runs=5, seed_offset=0)[0]
    world = WorldSim(graph, spec, np.random.default_rng(1))
    world.actors.clear()

    # Curve left starting straight for 18 m then turning +Y (R=6 m urban intersection turn)
    path_ego = np.vstack([
        np.column_stack([np.linspace(0.0, 18.0, 19), np.zeros(19)]),
        np.column_stack([18.0 + 6.0 * np.sin(np.linspace(0.1, 1.5, 14)),
                         6.0 * (1.0 - np.cos(np.linspace(0.1, 1.5, 14)))]),
    ])
    # Wall at 26 m straight ahead in world (+X) -> strictly OFF the turning swept path (>4 m away)
    world.actors.append(Actor(
        id=1, kind="wall", cls_name="wall",
        x=26.0, y=0.0, h=0.0, v=0.0, length=1.2, width=1.2, height=2.0, detectable_cam=False,
    ))
    assert _swept_path_hazard_dist(world, 0.0, 0.0, 0.0, path_ego, stop_horizon=28.0) is None

    # Now add a stationary car at 12 m center on straight approach -> IN swept path
    world.actors.append(Actor(
        id=2, kind="vehicle", cls_name="car",
        x=12.0, y=0.0, h=0.0, v=0.0, length=4.2, width=1.8, height=1.5,
    ))
    gap = _swept_path_hazard_dist(world, 0.0, 0.0, 0.0, path_ego, stop_horizon=28.0)
    assert gap is not None
    assert abs(gap - (12.0 - 0.5 * EGO_LENGTH - 2.1)) < 0.2


def test_run_scenario_is_deterministic(tmp_path):
    graph = CityGraph(load_v2_map())
    spec = generate_scenarios(graph, n_runs=3, seed_offset=0)[0]
    r1 = run_scenario(spec, graph, tmp_path / "r1", max_sim_s=20.0)
    r2 = run_scenario(spec, graph, tmp_path / "r2", max_sim_s=20.0)
    for k in ("route_completed", "route_progress", "collision", "false_aeb_episodes",
              "missed_aeb_episodes", "mean_lateral_error_m", "steering_reversals", "distance_m"):
        assert r1[k] == r2[k]


def test_harness_pedestrian_walks_without_vibrating_and_dets_have_category():
    from avsim.eval.scenario_suite import synthesize_sensors
    from avsim.fusion.camera_model import CameraModel
    from avsim.perception.class_map import VEHICLE, VRU

    graph = CityGraph(load_v2_map())
    spec = generate_scenarios(graph, n_runs=5, seed_offset=0)[0]
    world = WorldSim(graph, spec, np.random.default_rng(7))
    # Verify parked cars stay clear of junction centres (>= 22 m)
    for a in world.actors:
        if a.kind == "parked":
            assert all(np.hypot(a.x - j["centre"][0], a.y - j["centre"][1]) >= 22.0 for j in graph.data["junctions"])

    # Pedestrian placed near span edge must traverse smoothly rather than oscillating +-6 cm
    ped = Actor(id=99, kind="pedestrian", cls_name="person", x=0.0, y=0.0, h=0.0, v=1.2,
                length=0.65, width=0.65, height=1.72, walk_axis=(1.0, 0.0),
                walk_span=(-6.5, 6.5), walk_phase=6.45, target_v=1.2)
    world.actors = [ped]
    xs = []
    for i in range(1, 20):
        world.step(0.05, i * 0.05, 0.0, 0.0, 0.0, 0.0)
        xs.append(ped.x)
    # After flipping once at x=0.06, it must walk steadily past -0.8 m instead of vibrating at 0..0.06
    assert xs[-1] < -0.8

    # Synthetic camera detections must carry functional category from class_map
    car = Actor(id=100, kind="vehicle", cls_name="car", x=15.0, y=0.0, h=0.0, v=0.0,
                length=4.2, width=1.8, height=1.5)
    ped2 = Actor(id=101, kind="pedestrian", cls_name="person", x=12.0, y=2.0, h=0.0, v=1.0,
                 length=0.65, width=0.65, height=1.72)
    world.actors = [car, ped2]
    cam = CameraModel(960, 540, 60.0, 35.98, 1.32, 0.45)
    _, dets, _, _, _ = synthesize_sensors(world, 0.0, 0.0, 0.0, 0.0, cam, np.random.default_rng(0))
    by_cls = {d["class"]: d.get("category") for d in dets}
    assert by_cls.get("car") == VEHICLE
    assert by_cls.get("person") == VRU
