"""Phase 0.5 diagnostic audit (harness vs driving bugs).

Runs WITHOUT modifying any driving code (avsim/control/*, avsim/fusion/*,
avsim/server/threejs_bridge.py) and collects all 7 requested diagnostics:
1. Empty-road, all-green control runs across all 220 routes.
2. STOP_HOLD breakdown by stop reason, per seed.
3. False AEB breakdown by source (stopping_distance, lidar_safety_net, ttc) and perceived/GT cause.
4. Synthetic signal colour classification accuracy vs ground truth.
5. 3-second pre-collision braking trace for every non-ego collision.
6. Tick-by-tick trace for seeds 136, 149, and all missed-AEB seeds.
7. Jerk and lateral error on moving ticks only (v > 0.3 m/s).

NOTE: All scenarios, dynamics, and sensors are a virtual simulation.
"""
from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import tempfile
import time
from collections import Counter, deque
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest import mock

import numpy as np

from avsim.eval import scenario_suite as ss
from avsim.server import threejs_bridge as tb
from avsim.sim.threejs_map import _wrap

ROOT = Path(__file__).resolve().parents[2]
DIAG_OUT = ROOT / "reports" / "phase05_diagnostics.json"
LOGS_OUT = ROOT / "reports" / "phase05_tick_logs.json"


def _nearest_actor_info(world: ss.WorldSim, ego_x: float, ego_y: float, ego_h: float) -> dict | None:
    """Closest GT actor forward within 55 m (used ONLY for post-hoc false-AEB diagnosis)."""
    ch, sh = math.cos(ego_h), math.sin(ego_h)
    best = None
    best_d = 55.0
    for a in world.actors:
        rx, ry = a.x - ego_x, a.y - ego_y
        d = math.hypot(rx, ry)
        if d > best_d:
            continue
        ex, ey = rx * ch + ry * sh, -rx * sh + ry * ch
        if ex < -2.0:
            continue
        best_d = d
        best = {"kind": a.kind, "cls": a.cls_name, "ex": round(ex, 2), "ey": round(ey, 2),
                "dist": round(d, 2), "v": round(a.v, 2), "cut_in": a.cut_in_state}
    return best


def run_diag_scenario(spec: ss.ScenarioSpec, graph: ss.CityGraph, tmp_dir: Path,
                      empty_green: bool = False, capture_ticks: bool = False,
                      max_sim_s: float | None = None) -> dict:
    if max_sim_s is None:
        max_sim_s = max(90.0, spec.route_length_m / 2.2 + 55.0)
    rng = np.random.default_rng(spec.seed + 100000)
    world = ss.WorldSim(graph, spec, rng)
    if empty_green:
        world.actors.clear()

    s_ln = graph.lanes[spec.start_lane]
    p0 = s_ln.position(spec.start_s, 0.0)
    ego_x, ego_y = float(p0[0]), float(p0[1])
    ego_h = float(s_ln.heading_theta_at(spec.start_s))
    ego_v = 0.0
    ego_steer = 0.0
    prev_a = 0.0
    gear = "D"

    dest_ln = graph.lanes[spec.dest_lane]
    dest_xy = dest_ln.position(spec.dest_s, 0.0)

    hello = {
        "map": graph.data,
        "camera": {"width": ss.CAM_W, "height": ss.CAM_H, "hfov_deg": ss.CAM_HFOV, "vfov_deg": ss.CAM_VFOV,
                   "height_m": ss.CAM_HEIGHT_M, "forward_m": ss.CAM_FWD_M},
        "vehicle": {"max_steer_deg": math.degrees(ss.EGO_MAX_STEER_RAD), "wheelbase_m": ss.EGO_WHEELBASE},
        "set_kmh": spec.set_kmh,
    }

    current_frame = np.zeros((ss.CAM_H, ss.CAM_W, 3), dtype=np.uint8)
    perc_stub = ss._StubPerception(ss.CAM_W, ss.CAM_H)

    stop_hold_reasons: Counter[str] = Counter()
    false_aeb_by_source: Counter[str] = Counter()
    false_aeb_perceived: Counter[str] = Counter()
    false_aeb_gt_near: Counter[str] = Counter()
    sig_confusion: Counter[str] = Counter()

    moving_jerks_non_aeb: list[float] = []
    moving_lat_errors: list[float] = []
    ring_3s: deque[dict] = deque(maxlen=60)
    tick_log: list[dict] = []

    false_aeb_episodes = 0
    false_aeb_ticks = 0
    in_false_aeb = False
    missed_aeb_episodes = 0
    missed_aeb_ticks = 0
    in_missed_aeb = False
    aeb_ticks = 0
    collision = False
    ego_caused_collision = False
    collision_detail = None
    pre_collision_3s: list[dict] = []
    arrived = False
    max_route_prog = 0.0
    last_dbg: dict = {}
    last_nav: dict = {}
    last_sig: dict = {}
    last_lane: dict = {}

    n_steps = int(max_sim_s / ss.DT)
    with contextlib.ExitStack() as stack:
        stack.enter_context(mock.patch.object(tb, "PerceptionClient", return_value=perc_stub))
        stack.enter_context(mock.patch.object(tb, "RECORDINGS_DIR", tmp_dir))
        stack.enter_context(mock.patch.object(tb.cv2, "imdecode", side_effect=lambda *a, **k: current_frame))
        if empty_green:
            stack.enter_context(mock.patch.object(ss, "signal_state_gt", return_value=2))
        session = tb.ThreeJsAISession(hello)

        for seq in range(1, n_steps + 1):
            t = seq * ss.DT
            lidar_norm, dets, _, sig_gt, sig_d = ss.synthesize_sensors(
                world, ego_x, ego_y, ego_h, t, session.cam, rng, frame_buf=current_frame
            )
            perc_stub.next_dets = dets
            meta = {
                "seq": seq, "t": round(t, 3), "mode": "AUTOPILOT", "set_kmh": spec.set_kmh,
                "pose": {"x": round(ego_x, 4), "z": round(-ego_y, 4), "h": round(ego_h, 5),
                         "v": round(ego_v, 4), "steer": round(ego_steer, 5)},
                "vehicle": {"gear": gear},
                "driver": {"steer_cmd": round(ego_steer, 4), "tb_cmd": 0.0,
                           "indicator_left": False, "indicator_right": False},
                "cmd": {"route": spec.route},
                "lidar": np.round(lidar_norm, 4).tolist(),
            }
            reply = session.step(meta, b"x")
            act = reply.get("action") or {"steer": 0.0, "throttleBrake": 0.0, "gear": "D"}
            dbg = reply.get("decision") or {}
            sig_rep = reply.get("signal") or {}
            nav_rep = reply.get("nav") or {}
            lane_rep = reply.get("lane") or {}
            last_dbg, last_nav, last_sig, last_lane = dbg, nav_rep, sig_rep, lane_rep

            v_old = ego_v
            gear = act.get("gear", "D")
            tgt_steer = float(np.clip(act.get("steer", 0.0), -ss.EGO_MAX_STEER_RAD, ss.EGO_MAX_STEER_RAD))
            d_steer = np.clip(tgt_steer - ego_steer, -ss.EGO_STEER_RATE * ss.DT, ss.EGO_STEER_RATE * ss.DT)
            ego_steer = float(np.clip(ego_steer + d_steer, -ss.EGO_MAX_STEER_RAD, ss.EGO_MAX_STEER_RAD))
            tb_cmd = float(np.clip(act.get("throttleBrake", 0.0), -1.0, 1.0))
            if gear == "R":
                accel = -tb_cmd * ss.EGO_DRIVE_ACCEL if tb_cmd >= 0 else -tb_cmd * ss.EGO_BRAKE_DECEL
                ego_v = float(np.clip(ego_v + accel * ss.DT, -3.5, 0.0))
            else:
                accel = (tb_cmd * ss.EGO_DRIVE_ACCEL - 0.12 - 0.002 * ego_v * abs(ego_v)) if tb_cmd >= 0 else tb_cmd * ss.EGO_BRAKE_DECEL
                ego_v = max(0.0, float(ego_v + accel * ss.DT))
            v_mid = 0.5 * (v_old + ego_v)
            ego_h = _wrap(ego_h + (v_mid * math.tan(ego_steer) / ss.EGO_WHEELBASE) * ss.DT)
            ego_x += v_mid * math.cos(ego_h) * ss.DT
            ego_y += v_mid * math.sin(ego_h) * ss.DT

            a_inst = (ego_v - v_old) / ss.DT
            jerk = abs((a_inst - prev_a) / ss.DT) if seq > 2 else 0.0
            prev_a = a_inst
            is_aeb = bool(dbg.get("aeb")) or (dbg.get("state") == "AEB")

            route_err, prog = ss._route_lateral_error(world.route_arr, ego_x, ego_y)
            max_route_prog = max(max_route_prog, prog)
            lane_off = lane_rep.get("lateral_offset_m")
            lat_err = abs(float(lane_off)) if lane_off is not None else route_err
            if v_old > 0.3 or ego_v > 0.3:
                moving_lat_errors.append(lat_err)
                if seq > 2 and not is_aeb:
                    moving_jerks_non_aeb.append(jerk)

            if dbg.get("state") == "STOP_HOLD":
                key = f"{dbg.get('reason')}|nav={nav_rep.get('state')}:{nav_rep.get('yield_reason')}|sig={sig_rep.get('state')}"
                stop_hold_reasons[key] += 1

            if sig_gt is not None and sig_d is not None and sig_d < 85.0:
                pred = sig_rep.get("frame_state") if sig_rep.get("active") else "inactive"
                sig_confusion[f"gt={sig_gt}->pred={pred}|smoothed={sig_rep.get('state')}"] += 1

            world.step(ss.DT, t, ego_x, ego_y, ego_h, ego_v)

            hit_actor = None
            for a in world.actors:
                if a.collidable and ss._obb_overlap(ego_x, ego_y, ego_h, ss.EGO_LENGTH, ss.EGO_WIDTH,
                                                    a.x, a.y, a.h, a.length, a.width):
                    hit_actor = a
                    break

            stop_d = float(dbg.get("stopping_distance_m") or session.baseline.stopping_distance(abs(ego_v)))
            path_pts = reply.get("path")
            gt_gap = ss._swept_path_hazard_dist(world, ego_x, ego_y, ego_h, path_pts, stop_d + 2.0)

            if is_aeb:
                aeb_ticks += 1
                if gt_gap is None:
                    false_aeb_ticks += 1
                    if not in_false_aeb:
                        false_aeb_episodes += 1
                        in_false_aeb = True
                    src = str(dbg.get("aeb_source") or "unknown")
                    false_aeb_by_source[src] += 1
                    lead_id = dbg.get("lead_id")
                    lead_obj = next((o for o in reply.get("objects", []) if o.get("id") == lead_id), None)
                    if src == "stopping_distance" and lead_obj is not None:
                        pdesc = f"lead:{lead_obj.get('source')}:{lead_obj.get('category')}:zone={lead_obj.get('zone')}:cut_in={lead_obj.get('cut_in')}:v={lead_obj.get('speed_mps')}"
                    elif src == "lidar_safety_net":
                        pdesc = f"net_m={dbg.get('lidar_safety_net_m')}:roi_n={len(reply.get('objects', []))}"
                    elif src == "ttc" and lead_obj is not None:
                        pdesc = f"ttc:{lead_obj.get('source')}:{lead_obj.get('category')}:ttc={lead_obj.get('ttc_s')}"
                    else:
                        pdesc = f"{src}:no_lead"
                    false_aeb_perceived[pdesc.split(":net_m")[0] if src == "lidar_safety_net" else pdesc] += 1
                    near_gt = _nearest_actor_info(world, ego_x, ego_y, ego_h)
                    false_aeb_gt_near[near_gt["kind"] + ":" + near_gt["cls"] if near_gt else "none_within_55m"] += 1
                else:
                    in_false_aeb = False
            else:
                in_false_aeb = False

            critical_no_aeb = (not is_aeb) and ((hit_actor is not None) or (gt_gap is not None and gt_gap < 2.2 and ego_v > 2.5))
            if critical_no_aeb:
                missed_aeb_ticks += 1
                if not in_missed_aeb:
                    missed_aeb_episodes += 1
                    in_missed_aeb = True
            else:
                in_missed_aeb = False

            row = {
                "seq": seq, "t": round(t, 2), "x": round(ego_x, 2), "y": round(ego_y, 2),
                "h": round(ego_h, 3), "v": round(ego_v, 2), "steer_cmd": round(float(act.get("steer", 0.0)), 3),
                "tb": round(tb_cmd, 3), "state": dbg.get("state"), "reason": dbg.get("reason"),
                "aeb": is_aeb, "aeb_src": dbg.get("aeb_source"),
                "stop_d": round(stop_d, 2), "net_m": dbg.get("lidar_safety_net_m"),
                "lead_id": dbg.get("lead_id"), "lead_r": dbg.get("lead_range_m"),
                "haz_r": dbg.get("hazard_range_m"), "ttc": dbg.get("lead_ttc_s"),
                "gt_gap": round(gt_gap, 2) if gt_gap is not None else None,
                "sig": sig_rep.get("state"), "sig_raw": sig_rep.get("frame_state"), "sig_gt": sig_gt,
                "nav": f"{nav_rep.get('state')}:{nav_rep.get('yield_reason')}",
                "lane": lane_rep.get("lane_id"), "off": lane_off,
                "n_dets": len(dets), "n_objs": len(reply.get("objects", [])),
                "near_gt": _nearest_actor_info(world, ego_x, ego_y, ego_h) if (capture_ticks or hit_actor or critical_no_aeb) else None,
            }
            ring_3s.append(row)
            if capture_ticks:
                tick_log.append(row)

            if hit_actor is not None:
                collision = True
                ego_caused_collision = abs(ego_v) > 0.25 or hit_actor.kind in ("parked", "pedestrian", "wall")
                collision_detail = f"{hit_actor.kind}:{hit_actor.cls_name} v={hit_actor.v:.2f} cut_in={hit_actor.cut_in_state} at t={t:.2f}s"
                pre_collision_3s = list(ring_3s)
                break

            dist_to_dest = float(np.hypot(*(dest_xy - np.array([ego_x, ego_y]))))
            if nav_rep.get("state") == "arrived" or (dist_to_dest < 5.5 and max_route_prog > 0.85):
                arrived = True
                break

    # Backfill tick_log if missed_aeb occurred during run even if not pre-flagged
    if missed_aeb_episodes > 0 and not capture_ticks:
        pass

    return {
        "seed": spec.seed,
        "archetype": spec.archetype,
        "empty_green": empty_green,
        "route_length_m": spec.route_length_m,
        "route_completed": arrived and not collision,
        "route_progress": round(max_route_prog * 100.0, 1),
        "collision": collision,
        "ego_caused_collision": ego_caused_collision,
        "collision_detail": collision_detail,
        "false_aeb_episodes": false_aeb_episodes,
        "false_aeb_ticks": false_aeb_ticks,
        "aeb_ticks": aeb_ticks,
        "missed_aeb_episodes": missed_aeb_episodes,
        "missed_aeb_ticks": missed_aeb_ticks,
        "stop_hold_reasons": dict(stop_hold_reasons),
        "false_aeb_by_source": dict(false_aeb_by_source),
        "false_aeb_perceived": dict(false_aeb_perceived),
        "false_aeb_gt_near": dict(false_aeb_gt_near),
        "sig_confusion": dict(sig_confusion),
        "moving_jerk_ticks": len(moving_jerks_non_aeb),
        "moving_jerk_ok_ticks": sum(j <= 2.5 for j in moving_jerks_non_aeb),
        "moving_max_non_aeb_jerk": round(max(moving_jerks_non_aeb), 3) if moving_jerks_non_aeb else 0.0,
        "moving_lat_errors_sum": round(float(sum(moving_lat_errors)), 4),
        "moving_lat_errors_count": len(moving_lat_errors),
        "moving_mean_lat_err": round(float(np.mean(moving_lat_errors)), 3) if moving_lat_errors else 0.0,
        "pre_collision_3s": pre_collision_3s,
        "end_state": {
            "t": round(t, 1) if n_steps else 0.0,
            "state": last_dbg.get("state"), "reason": last_dbg.get("reason"),
            "nav": last_nav.get("state"), "nav_reason": last_nav.get("reason"), "nav_yield": last_nav.get("yield_reason"),
            "sig": last_sig, "lane": last_lane,
        },
        "tick_log": tick_log,
    }


_G: ss.CityGraph | None = None
_TMP: Path | None = None


def _init_w(td: str) -> None:
    global _G, _TMP
    _G = ss.CityGraph(ss.load_v2_map())
    _TMP = Path(td)


def _work(args: tuple) -> dict:
    spec, empty_green, capture_ticks = args
    assert _G is not None and _TMP is not None
    return run_diag_scenario(spec, _G, _TMP, empty_green=empty_green, capture_ticks=capture_ticks)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=220)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--baseline", type=Path, default=ROOT / "reports" / "phase0_baseline.json")
    args = ap.parse_args()

    t0 = time.perf_counter()
    graph = ss.CityGraph(ss.load_v2_map())
    specs = ss.generate_scenarios(graph, n_runs=args.runs, seed_offset=0)
    print(f"[diag] generated {len(specs)} specs in {time.perf_counter() - t0:.1f}s", flush=True)

    # Identify seeds needing full tick-by-tick logs from existing Phase 0 report if available
    log_seeds = {136, 149}
    if args.baseline.exists():
        base = json.loads(args.baseline.read_text())
        for sc in base.get("scenarios", []):
            if sc.get("missed_aeb_episodes", 0) > 0 or sc.get("ego_caused_collision"):
                log_seeds.add(int(sc["seed"]))
    print(f"[diag] full tick logs for seeds: {sorted(log_seeds)}", flush=True)

    with tempfile.TemporaryDirectory() as td:
        with ProcessPoolExecutor(max_workers=min(args.workers, os.cpu_count() or 1),
                               initializer=_init_w, initargs=(td,)) as pool:
            ctrl_res = []
            for idx, r in enumerate(pool.map(_work, [(sp, True, False) for sp in specs]), 1):
                ctrl_res.append(r)
                if idx % 50 == 0 or idx == len(specs):
                    print(f"[diag:ctrl] {idx}/{len(specs)} ({time.perf_counter() - t0:.1f}s)", flush=True)
            for r in ctrl_res:
                r.pop("tick_log", None)
            DIAG_OUT.parent.mkdir(parents=True, exist_ok=True)
            (DIAG_OUT.parent / "phase05_control.json").write_text(json.dumps(ctrl_res))
            ctrl_ok = sum(1 for r in ctrl_res if r["route_completed"])
            ctrl_aeb = sum(r["aeb_ticks"] for r in ctrl_res)
            print(f"[diag] control suite done: {ctrl_ok}/{len(ctrl_res)} completed, {ctrl_aeb} AEB ticks ({time.perf_counter() - t0:.1f}s)", flush=True)

            full_res = []
            for idx, r in enumerate(pool.map(_work, [(sp, False, sp.seed in log_seeds) for sp in specs]), 1):
                full_res.append(r)
                if idx % 25 == 0 or idx == len(specs):
                    print(f"[diag:full] {idx}/{len(specs)} ({time.perf_counter() - t0:.1f}s)", flush=True)
            print(f"[diag] full diag suite done in {time.perf_counter() - t0:.1f}s", flush=True)

    # Re-capture any new missed_aeb seeds if they weren't in log_seeds
    extra = [r["seed"] for r in full_res if r["missed_aeb_episodes"] > 0 and r["seed"] not in log_seeds]
    if extra:
        with tempfile.TemporaryDirectory() as td:
            for sid in extra:
                full_res[sid] = run_diag_scenario(specs[sid], graph, Path(td), empty_green=False, capture_ticks=True)

    tick_logs = {str(r["seed"]): r.pop("tick_log") for r in full_res if r["tick_log"]}
    for r in ctrl_res:
        r.pop("tick_log", None)
    for r in full_res:
        r.pop("tick_log", None)

    out = {"control": ctrl_res, "full": full_res}
    DIAG_OUT.parent.mkdir(parents=True, exist_ok=True)
    DIAG_OUT.write_text(json.dumps(out))
    LOGS_OUT.write_text(json.dumps(tick_logs))
    print(f"[diag] wrote {DIAG_OUT} and {LOGS_OUT}", flush=True)


if __name__ == "__main__":
    main()
