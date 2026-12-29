"""Phase 0+ closed-loop evaluation suite for the Three.js autonomous driving stack.

Runs >= 200 deterministic seeded scenarios across the exported v2 city HD map
(avsim/eval/threejs_v2_map.json), covering every road segment, junction type
(signal, stop, give_way, roundabout, priority), and travel direction with dynamic
traffic, pedestrians, adjacent-lane cut-ins, parked vehicles, and roadside walls.

Ground truth is used ONLY to synthesize sensor observations (720-ray LiDAR,
forward 60-deg camera detections + signal lamp pixels) and to score safety/comfort
outcomes. All driving decisions pass through the unaltered production pipeline
(ThreeJsAISession: SceneFusion, SignalPlanner, RouteFollower, RecoveryPlanner,
DecisionEngine, SafetySupervisor).

NOTE: All scenarios, dynamics, and sensors here are a virtual simulation.
"""
from __future__ import annotations

import argparse
import contextlib
import heapq
import json
import math
import os
import tempfile
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

from avsim.perception.class_map import category_of
from avsim.server import threejs_bridge as tb
from avsim.sim.threejs_map import ThreeMap, _wrap
from scripts.threejs_autopilot_eval import summarize as summarize_eval_log

MAP_PATH = Path(__file__).resolve().parent / "threejs_v2_map.json"
DEFAULT_OUT = Path(__file__).resolve().parents[2] / "reports" / "phase0_baseline.json"

# Vehicle dimensions & dynamics matching web/src/three/dynamics.ts
EGO_LENGTH = 4.24
EGO_WIDTH = 1.78
EGO_WHEELBASE = 2.64
EGO_MAX_STEER_RAD = 0.61
EGO_STEER_RATE = 1.6
EGO_DRIVE_ACCEL = 6.8
EGO_BRAKE_DECEL = 9.0
DT = 0.05
LIDAR_RAYS = 720
LIDAR_RANGE_M = 50.0
CAM_W, CAM_H = 960, 540
CAM_HFOV, CAM_VFOV = 60.0, 35.98
CAM_HEIGHT_M, CAM_FWD_M = 1.32, 0.45

# Signal timing matching web/src/three/city/network.ts signalState()
SIGNAL_CYCLE_S = 30.0
ROADS_GRID = (-120.0, 0.0, 120.0)


def load_v2_map(path: Path = MAP_PATH) -> dict:
    return json.loads(path.read_text(encoding="utf-8-sig"))


def signal_state_gt(jn: dict, axis: int, t: float) -> int:
    """Exact ground-truth signal phase matching network.ts: 0=red, 1=yellow, 2=green."""
    ox, tz = float(jn["centre"][0]), -float(jn["centre"][1])
    i = ROADS_GRID.index(ox) if ox in ROADS_GRID else ox / 97.0
    j = ROADS_GRID.index(tz) if tz in ROADS_GRID else tz / 89.0
    p = (t + i * 7.3 + j * 4.1) % SIGNAL_CYCLE_S
    q = (p + SIGNAL_CYCLE_S / 2.0) % SIGNAL_CYCLE_S if axis else p
    return 2 if q < 10.0 else 1 if q < 13.0 else 0


@dataclass
class Actor:
    """Ground-truth traffic vehicle, parked car, VRU, or static roadside obstacle."""

    id: int
    kind: str                  # vehicle | parked | pedestrian | cyclist | wall
    cls_name: str              # car | truck | bus | motorcycle | bicycle | person | wall
    x: float
    y: float                   # ThreeMap world Y (= -three.z)
    h: float                   # heading rad (CCW in ThreeMap XY)
    v: float                   # speed m/s
    length: float
    width: float
    height: float
    seg_id: str | None = None
    lane_id: str | None = None
    s: float = 0.0
    lat: float = 0.0
    target_v: float = 10.0
    pause_until_t: float = 0.0
    cut_in_state: str = "none"   # none | armed | active | done
    cut_in_trigger_d: float = 20.0
    cut_in_target_lat: float = 0.0
    walk_axis: tuple[float, float] = (0.0, 0.0)
    walk_span: tuple[float, float] = (-5.0, 5.0)
    walk_phase: float = 0.0
    collidable: bool = True
    detectable_cam: bool = True


class CityGraph:
    """Static HD-map graph builder & Dijkstra route planner mirroring nav/route.ts."""

    DELAY = {"signal": 14.0, "stop": 7.0, "give_way": 3.0, "roundabout": 4.0, "priority": 0.0}
    LC_DIST = 35.0
    LC_COST = 4.0

    def __init__(self, data: dict):
        self.data = data
        self.tmap = ThreeMap(data)
        self.seg_meta = {s["id"]: s for s in data["segments"]}
        self.jn_meta = {j["id"]: j for j in data["junctions"]}
        self.lanes: dict[str, object] = {}
        self.lane_seg: dict[str, str] = {}
        self.lane_idx: dict[str, int] = {}
        self.lane_kmh: dict[str, float] = {}
        self.lane_controls: dict[str, list[dict]] = {}
        self.conns_from: dict[str, list[dict]] = {}
        self.next_lane: dict[str, str] = {}

        for sdict in data["segments"]:
            sid = sdict["id"]
            seg = self.tmap.segments[sid]
            for idx, ln in enumerate(seg.lanes):
                self.lanes[ln.id] = ln
                self.lane_seg[ln.id] = sid
                self.lane_idx[ln.id] = idx
                self.lane_kmh[ln.id] = float(sdict.get("speed_kmh", 40.0))
                self.lane_controls[ln.id] = list(sdict.get("controls", []))
        for c in data["connectors"]:
            self.conns_from.setdefault(c["from"], []).append(c)

        # Link sequential lanes via endpoint proximity
        for sdict in data["segments"]:
            seg = self.tmap.segments[sdict["id"]]
            if seg.next is None:
                continue
            for ln in seg.lanes:
                p_end = ln.position(ln.length, 0.0)
                best_n, best_d = None, 1.2
                for nl in seg.next.lanes:
                    d = float(np.hypot(*(p_end - nl.position(0.0, 0.0))))
                    if d < best_d:
                        best_n, best_d = nl.id, d
                if best_n is not None:
                    self.next_lane[ln.id] = best_n

        self.straight_seg_ids = [
            s["id"] for s in data["segments"]
            if all(l["kind"] == "straight" for l in s["lanes"]) and self.tmap.segments[s["id"]].length >= 25.0
        ]
        self.all_seg_ids = [s["id"] for s in data["segments"]]

    def seg_direction(self, seg_id: str) -> str:
        ln = self.tmap.segments[seg_id].lanes[0]
        if hasattr(ln, "center"):
            return "CURVE"
        dx, dy = math.cos(ln.heading), math.sin(ln.heading)
        if abs(dx) >= abs(dy):
            return "E" if dx > 0 else "W"
        return "N" if dy > 0 else "S"

    def _pass_penalty(self, lane_id: str, s0: float, s1: float) -> float:
        return sum(
            self.DELAY.get(c["control"], 0.0) * 0.6
            for c in self.lane_controls.get(lane_id, [])
            if s0 < c["s"] <= s1 and c["control"] != "roundabout"
        )

    def plan_route(self, from_lane_id: str, s0: float, to_lane_id: str, s_dest: float,
                   route_id: str = "r0") -> tuple[dict, list[np.ndarray], list[str]] | None:
        """Shortest expected-time A* route producing exact RouteFollower legs + world centerline."""
        dest_xy = self.lanes[to_lane_id].position(s_dest, 0.0)
        dest_key = (to_lane_id, round(s_dest, 1), "arr")
        start_key = (from_lane_id, round(s0, 1), "start")
        dist: dict[tuple, float] = {start_key: 0.0}
        prev: dict[tuple, tuple[tuple, dict]] = {}

        def h_fn(lid: str, s_val: float) -> float:
            p = self.lanes[lid].position(s_val, 0.0)
            return float(np.hypot(dest_xy[0] - p[0], dest_xy[1] - p[1])) / 12.5

        heap: list[tuple[float, float, tuple]] = [(h_fn(from_lane_id, s0), 0.0, start_key)]
        goal = None
        guard = 0

        while heap and guard < 20000:
            guard += 1
            _, c, k = heapq.heappop(heap)
            if c > dist.get(k, float("inf")):
                continue
            lid, s_cur, kind = k
            if lid == to_lane_id and abs(s_cur - s_dest) < 0.2 and kind == "arr":
                goal = k
                break
            ln = self.lanes[lid]
            v = max(4.0, (min(self.lane_kmh[lid], 45.0) / 3.6) * 0.72)

            def push(nk: tuple, nc: float, edge: dict) -> None:
                if nc < dist.get(nk, float("inf")):
                    dist[nk] = nc
                    prev[nk] = (k, edge)
                    heapq.heappush(heap, (nc + h_fn(nk[0], nk[1]), nc, nk))

            # 1) Connectors leaving this lane
            for cn in self.conns_from.get(lid, []):
                if cn["s_from"] < s_cur - 0.01:
                    continue
                cost = c + (cn["s_from"] - s_cur) / v + self._pass_penalty(lid, s_cur, cn["s_from"] - 0.5)
                jn = self.jn_meta[cn["junction"]]
                aps = [a for a in self.lane_controls.get(lid, []) if a["junction"] == cn["junction"]]
                ctrl = aps[0]["control"] if aps else jn["type"]
                pts = np.asarray(cn["pts"], dtype=float)
                cn_len = float(np.hypot(*np.diff(pts, axis=0).T).sum()) if len(pts) > 1 else 5.0
                turn_pen = 3.0 if cn["turn"] == "right" else 1.0 if cn["turn"] == "left" else 0.0
                cc = cost + cn_len / 5.5 + 4.0 + self.DELAY.get(ctrl, 0.0) + turn_pen
                push((cn["to"], round(cn["s_to"], 1), "arr"), cc, {"type": "conn", "conn": cn})

            # 2) Destination along current lane
            if lid == to_lane_id and s_dest > s_cur + 0.5:
                cost = c + (s_dest - s_cur) / v + self._pass_penalty(lid, s_cur, s_dest)
                push(dest_key, cost, {"type": "along", "s_to": s_dest})

            # 3) Next segment continuation
            nlid = self.next_lane.get(lid)
            if nlid is not None:
                cost = c + (ln.length - s_cur) / v + self._pass_penalty(lid, s_cur, ln.length)
                push((nlid, 0.0, "arr"), cost, {"type": "next", "to_lane": nlid})

            # 4) Parallel lane change inside straight multi-lane segments
            if kind != "lc" and not hasattr(ln, "center"):
                seg = self.tmap.segments[self.lane_seg[lid]]
                for oln in seg.lanes:
                    if oln.id == lid or abs(self.lane_idx[oln.id] - self.lane_idx[lid]) != 1:
                        continue
                    if s_cur + self.LC_DIST + 5.0 > oln.length:
                        continue
                    if any(s_cur < a["sc"] < s_cur + self.LC_DIST + 8.0 for a in self.lane_controls.get(lid, [])):
                        continue
                    push((oln.id, round(s_cur + self.LC_DIST, 1), "lc"), c + self.LC_DIST / v + self.LC_COST,
                         {"type": "lc", "to_lane": oln.id, "s_to": s_cur + self.LC_DIST})

        if goal is None:
            return None

        edges = []
        k = goal
        while k in prev:
            pk, edge = prev[k]
            edges.append((pk, edge))
            k = pk
        edges.reverse()

        legs: list[dict] = []
        pts: list[np.ndarray] = []
        jn_types: list[str] = []

        def sample_lane(lid: str, sa: float, sb: float) -> None:
            ln = self.lanes[lid]
            step = 3.0
            s = sa
            while s < sb:
                pts.append(ln.position(s, 0.0))
                s += step
            pts.append(ln.position(sb, 0.0))

        cur_lid, cur_s = from_lane_id, s0
        for _, edge in edges:
            et = edge["type"]
            if et == "along":
                sample_lane(cur_lid, cur_s, edge["s_to"])
                cur_s = edge["s_to"]
            elif et == "lc":
                sample_lane(cur_lid, cur_s, cur_s)
                cur_lid = edge["to_lane"]
                cur_s = edge["s_to"]
            elif et == "next":
                ln = self.lanes[cur_lid]
                sample_lane(cur_lid, cur_s, ln.length)
                legs.append({"seg": self.lane_seg[cur_lid], "lane": cur_lid, "s_end": float(ln.length),
                             "exit": {"next": True}})
                cur_lid = edge["to_lane"]
                cur_s = 0.0
            elif et == "conn":
                cn = edge["conn"]
                sample_lane(cur_lid, cur_s, cn["s_from"])
                legs.append({"seg": self.lane_seg[cur_lid], "lane": cur_lid, "s_end": float(cn["s_from"]),
                             "exit": {"conn": cn["id"]}})
                for p in cn["pts"]:
                    pts.append(np.asarray(p, dtype=float))
                jn_types.append(self.jn_meta[cn["junction"]]["type"])
                cur_lid = cn["to"]
                cur_s = float(cn["s_to"])

        legs.append({"seg": self.lane_seg[cur_lid], "lane": cur_lid, "s_end": float(s_dest),
                     "exit": {"dest": True}})
        # Collect approach control types along route legs
        for leg in legs:
            for a in self.lane_controls.get(leg["lane"], []):
                if a["s"] <= leg["s_end"] + 2.0 and a["control"] not in jn_types:
                    jn_types.append(a["control"])
        return {"id": route_id, "legs": legs}, pts, jn_types


@dataclass
class ScenarioSpec:
    seed: int
    archetype: str
    start_seg: str
    start_lane: str
    start_s: float
    dest_seg: str
    dest_lane: str
    dest_s: float
    set_kmh: float
    route: dict
    route_pts: list[np.ndarray]
    route_length_m: float
    junction_types: list[str]
    directions: list[str]
    segments_touched: list[str]


def _ray_boxes_intersect(ox: float, oy: float, dx: np.ndarray, dy: np.ndarray,
                         actors: list[Actor], max_range: float) -> np.ndarray:
    """Vectorized 720-ray intersection in world XY against actor OBBs."""
    best = np.full(len(dx), max_range, dtype=float)
    for a in actors:
        dist_c = math.hypot(a.x - ox, a.y - oy)
        half_diag = 0.5 * math.hypot(a.length, a.width)
        if dist_c - half_diag > max_range:
            continue
        ca, sa = math.cos(a.h), math.sin(a.h)
        # Ray origin and direction in box-local frame
        rx0 = ox - a.x
        ry0 = oy - a.y
        lx0 = rx0 * ca + ry0 * sa
        ly0 = -rx0 * sa + ry0 * ca
        ldx = dx * ca + dy * sa
        ldy = -dx * sa + dy * ca
        hx, hy = a.length * 0.5, a.width * 0.5
        invx = np.where(np.abs(ldx) > 1e-8, 1.0 / np.where(np.abs(ldx) > 1e-8, ldx, 1.0), 1e12)
        invy = np.where(np.abs(ldy) > 1e-8, 1.0 / np.where(np.abs(ldy) > 1e-8, ldy, 1.0), 1e12)
        t1x, t2x = (-hx - lx0) * invx, (hx - lx0) * invx
        t1y, t2y = (-hy - ly0) * invy, (hy - ly0) * invy
        tmin = np.maximum(np.minimum(t1x, t2x), np.minimum(t1y, t2y))
        tmax = np.minimum(np.maximum(t1x, t2x), np.maximum(t1y, t2y))
        hit = (tmax >= np.maximum(0.05, tmin)) & (tmin < best)
        if hit.any():
            best[hit] = np.minimum(best[hit], np.maximum(tmin[hit], 0.05))
    return best


def _obb_overlap(x1: float, y1: float, h1: float, l1: float, w1: float,
                 x2: float, y2: float, h2: float, l2: float, w2: float) -> bool:
    """2D SAT overlap check between two oriented bounding boxes."""
    dx, dy = x2 - x1, y2 - y1
    if dx * dx + dy * dy > ((l1 + w1 + l2 + w2) * 0.5) ** 2:
        return False
    axes = ((math.cos(h1), math.sin(h1)), (-math.sin(h1), math.cos(h1)),
            (math.cos(h2), math.sin(h2)), (-math.sin(h2), math.cos(h2)))
    u1, v1 = axes[0], axes[1]
    u2, v2 = axes[2], axes[3]
    for ax, ay in axes:
        proj = abs(dx * ax + dy * ay)
        r1 = abs(u1[0] * ax + u1[1] * ay) * (l1 * 0.5) + abs(v1[0] * ax + v1[1] * ay) * (w1 * 0.5)
        r2 = abs(u2[0] * ax + u2[1] * ay) * (l2 * 0.5) + abs(v2[0] * ax + v2[1] * ay) * (w2 * 0.5)
        if proj > r1 + r2:
            return False
    return True


def _draw_signal_lamp(frame: np.ndarray, bbox: list[float], state: int) -> None:
    """Paint bright BGR signal lamp inside bbox so classify_signal reads real pixels."""
    h_img, w_img = frame.shape[:2]
    x1, y1, x2, y2 = int(round(bbox[0])), int(round(bbox[1])), int(round(bbox[2])), int(round(bbox[3]))
    x1, y1 = max(0, x1), max(0, y1)
    x2, y2 = min(w_img, x2), min(h_img, y2)
    if x2 - x1 < 4 or y2 - y1 < 6:
        return
    # Dark housing
    frame[y1:y2, x1:x2] = (30, 30, 30)
    cx = (x1 + x2) // 2
    hw = max(1, (x2 - x1) // 4)
    # 0=red (top third), 1=yellow (mid third), 2=green (bottom third)
    row_idx = 0 if state == 0 else 1 if state == 1 else 2
    ry0 = y1 + ((y2 - y1) * row_idx) // 3 + 1
    ry1 = y1 + ((y2 - y1) * (row_idx + 1)) // 3 - 1
    ry1 = max(ry0 + 1, min(y2, ry1))
    bgr = (20, 20, 250) if state == 0 else (10, 220, 245) if state == 1 else (60, 245, 20)
    frame[ry0:ry1, max(0, cx - hw):min(w_img, cx + hw + 1)] = bgr


class _StubPerception:
    """In-memory PerceptionClient drop-in fed by GT camera detections without YOLO subprocess."""

    def __init__(self, width: int, height: int, model_path: str | None = None):
        self.width = width
        self.height = height
        self.pending: dict[int, dict] = {}
        self.last_out: dict | None = None
        self.next_dets: list[dict] = []

    def publish(self, frame, seq: int, t: float) -> None:
        self.pending[seq] = {"frame_id": seq, "sim_time": t, "objects": list(self.next_dets)}

    def poll(self, block_s: float = 0.0):
        if self.pending:
            seq = max(self.pending)
            self.last_out = self.pending.pop(seq)
        return self.last_out

    def status(self, seq: int = 0) -> dict:
        return {"alive": True, "fps": 20.0, "inference_ms": 0.5, "frame_id": seq}

    def reset_tracker(self) -> None:
        self.pending.clear()
        self.last_out = None
        self.next_dets = []

    def close(self) -> None:
        pass


class WorldSim:
    """Ground-truth traffic, VRUs, cut-ins, parked vehicles, and static barriers for one seeded run."""

    def __init__(self, graph: CityGraph, spec: ScenarioSpec, rng: np.random.Generator):
        self.graph = graph
        self.spec = spec
        self.rng = rng
        self.actors: list[Actor] = []
        self._next_id = 1
        self.t_offset = float(rng.uniform(0.0, SIGNAL_CYCLE_S))
        self.route_arr = np.asarray(spec.route_pts, dtype=float)
        self._populate()

    def _add_actor(self, **kw) -> Actor:
        a = Actor(id=self._next_id, **kw)
        self._next_id += 1
        self.actors.append(a)
        return a

    def _populate(self) -> None:
        g = self.graph
        ego_start = g.lanes[self.spec.start_lane].position(self.spec.start_s, 0.0)
        route_pts = self.route_arr

        # 1) Background traffic along route legs and intersecting roads (16-26 actors)
        n_traffic = int(self.rng.integers(16, 27))
        seg_pool = list(dict.fromkeys(self.spec.segments_touched + list(self.rng.choice(g.all_seg_ids, size=min(12, len(g.all_seg_ids)), replace=False))))
        types = [("car", 4.3, 1.8, 1.5, 0.65), ("truck", 6.8, 2.2, 2.6, 0.12),
                 ("bus", 8.8, 2.4, 3.0, 0.08), ("motorcycle", 2.1, 0.85, 1.3, 0.15)]
        probs = [t[4] for t in types]

        for _ in range(n_traffic):
            sid = str(self.rng.choice(seg_pool))
            seg = g.tmap.segments[sid]
            ln = seg.lanes[int(self.rng.integers(0, len(seg.lanes)))]
            if ln.length < 18.0:
                continue
            s = float(self.rng.uniform(8.0, ln.length - 8.0))
            pos = ln.position(s, 0.0)
            if np.hypot(*(pos - ego_start)) < 18.0:
                continue
            if any(np.hypot(*(pos - np.array([a.x, a.y]))) < 9.5 for a in self.actors):
                continue
            t_idx = int(self.rng.choice(len(types), p=probs))
            cls_name, L, W, H, _ = types[t_idx]
            target_v = float(self.rng.uniform(6.0, min(g.lane_kmh[ln.id], 45.0) / 3.6))
            self._add_actor(
                kind="cyclist" if cls_name in ("motorcycle", "bicycle") else "vehicle",
                cls_name=cls_name, x=float(pos[0]), y=float(pos[1]),
                h=float(ln.heading_theta_at(s)), v=target_v * 0.7,
                length=L, width=W, height=H, seg_id=sid, lane_id=ln.id, s=s,
                target_v=target_v,
            )

        # 2) Lead traffic / temporarily stopped car on first straight leg (resumes after brief queue)
        first_leg = self.spec.route["legs"][0]
        ln0 = g.lanes[first_leg["lane"]]
        if not hasattr(ln0, "center") and first_leg["s_end"] - self.spec.start_s > 45.0 and self.rng.random() < 0.7:
            s_lead = self.spec.start_s + float(self.rng.uniform(25.0, min(42.0, first_leg["s_end"] - self.spec.start_s - 12.0)))
            pos = ln0.position(s_lead, 0.0)
            stopped_start = (self.spec.archetype == "stopped") or (self.rng.random() < 0.35)
            self._add_actor(
                kind="vehicle", cls_name="car", x=float(pos[0]), y=float(pos[1]),
                h=float(ln0.heading_theta_at(s_lead)), v=0.0 if stopped_start else 6.5,
                length=4.3, width=1.8, height=1.5, seg_id=first_leg["seg"], lane_id=ln0.id, s=s_lead,
                target_v=7.5,
                pause_until_t=float(self.rng.uniform(3.5, 9.5)) if stopped_start else 0.0,
            )

        # 3) Parked cars along kerbside on route segments (2-5) without walling off 1-lane roads
        n_parked = int(self.rng.integers(2, 6))
        for _ in range(n_parked):
            sid = str(self.rng.choice(self.spec.segments_touched))
            seg = g.tmap.segments[sid]
            ln = seg.lanes[0]  # kerb lane (sorted leftmost first in keep-left network)
            if hasattr(ln, "center") or ln.length < 40.0:
                continue
            s_p = float(self.rng.uniform(14.0, ln.length - 14.0))
            lat_p = -ln.width * 0.5 - 0.95 if len(seg.lanes) == 1 else -ln.width * 0.5 - float(self.rng.uniform(0.45, 0.95))
            pos = ln.position(s_p, lat_p)
            if np.hypot(*(pos - ego_start)) < 20.0:
                continue
            if any(np.hypot(*(pos - np.asarray(j["centre"], dtype=float))) < 22.0 for j in g.data["junctions"]):
                continue
            if any(np.hypot(*(pos - np.array([a.x, a.y]))) < 8.0 for a in self.actors):
                continue
            self._add_actor(
                kind="parked", cls_name="car", x=float(pos[0]), y=float(pos[1]),
                h=float(ln.heading_theta_at(s_p)), v=0.0,
                length=4.2, width=1.75, height=1.5, seg_id=sid, lane_id=ln.id, s=s_p, lat=lat_p, target_v=0.0,
            )

        # 4) Adjacent-lane cut-in vehicle on multi-lane straight segments
        if self.spec.archetype in ("cut_in", "mixed") or self.rng.random() < 0.45:
            for leg in self.spec.route["legs"]:
                seg = g.tmap.segments[leg["seg"]]
                ln = g.lanes[leg["lane"]]
                if len(seg.lanes) < 2 or hasattr(ln, "center"):
                    continue
                adj = [ol for ol in seg.lanes if ol.id != ln.id][0]
                s_ci = min(ln.length - 15.0, (self.spec.start_s + 22.0 if leg is first_leg else 25.0))
                if s_ci <= 10.0 or s_ci >= leg["s_end"] - 10.0:
                    continue
                pos = adj.position(s_ci, 0.0)
                if np.hypot(*(pos - ego_start)) < 10.0:
                    continue
                _, lat_in_ego = ln.local_coordinates(pos)
                self._add_actor(
                    kind="vehicle", cls_name="car", x=float(pos[0]), y=float(pos[1]),
                    h=float(adj.heading_theta_at(s_ci)), v=7.5, length=4.3, width=1.8, height=1.5,
                    seg_id=seg.id, lane_id=adj.id, s=s_ci, target_v=8.5,
                    cut_in_state="armed", cut_in_trigger_d=float(self.rng.uniform(14.0, 26.0)),
                    cut_in_target_lat=-lat_in_ego,
                )
                break

        # 5) Pedestrians (6-12): crossing near route waypoints or walking parallel
        n_peds = int(self.rng.integers(6, 13))
        if len(route_pts) >= 4:
            for pi in range(n_peds):
                idx = int(self.rng.integers(2, max(3, len(route_pts) - 1)))
                p0 = route_pts[idx]
                p1 = route_pts[min(idx + 1, len(route_pts) - 1)]
                tan = p1 - p0
                nrm = float(np.hypot(*tan))
                if nrm < 0.5:
                    continue
                u = tan / nrm
                perp = np.array([-u[1], u[0]])
                if np.hypot(*(p0 - ego_start)) < 22.0:
                    continue
                crossing = (pi < n_peds // 2) or (self.spec.archetype == "pedestrian")
                side = 1.0 if self.rng.random() < 0.5 else -1.0
                off0 = float(self.rng.uniform(4.2, 6.2)) * side
                pos = p0 + perp * off0
                walk_dir = -perp * side if crossing else u
                walk_speed = float(self.rng.uniform(0.9, 1.45)) if crossing else float(self.rng.uniform(0.6, 1.1))
                self._add_actor(
                    kind="pedestrian", cls_name="person",
                    x=float(pos[0]), y=float(pos[1]),
                    h=float(math.atan2(walk_dir[1], walk_dir[0])),
                    v=walk_speed, length=0.65, width=0.65, height=1.72,
                    walk_axis=(float(walk_dir[0]), float(walk_dir[1])),
                    walk_span=(-6.5, 6.5) if crossing else (-12.0, 12.0),
                    walk_phase=float(self.rng.uniform(-4.0, 4.0)),
                    target_v=walk_speed,
                )

        # 6) Roadside off-road static walls / poles near curves and junction exits (LiDAR sees, camera ignores)
        for leg in self.spec.route["legs"]:
            ln = g.lanes[leg["lane"]]
            for frac in (0.35, 0.75):
                s_w = ln.length * frac
                for side in (-1.0, 1.0):
                    lat_w = side * (ln.width * 0.5 + float(self.rng.uniform(1.4, 3.0)))
                    pw = ln.position(s_w, lat_w)
                    # Only place if strictly outside EVERY road surface (tests off-path LiDAR filtering!)
                    if not g.tmap.on_road(pw[None, :], margin=0.8)[0]:
                        self._add_actor(
                            kind="wall", cls_name="wall", x=float(pw[0]), y=float(pw[1]),
                            h=float(ln.heading_theta_at(s_w)), v=0.0,
                            length=1.2, width=1.2, height=2.2,
                            detectable_cam=False,
                        )

    def step(self, dt: float, t: float, ego_x: float, ego_y: float, ego_h: float, ego_v: float) -> None:
        g = self.graph
        t_sig = t + self.t_offset
        for a in self.actors:
            if a.kind in ("parked", "wall"):
                continue
            if a.kind == "pedestrian":
                # Reciprocating crossing across the road (reflect walk_phase cleanly so pedestrians never stall/jitter)
                d_ego = math.hypot(a.x - ego_x, a.y - ego_y)
                if d_ego > 65.0:
                    continue
                lo, hi = a.walk_span
                span_len = max(hi - lo, 1.0)
                a.walk_phase += a.v * dt
                if a.walk_phase >= hi:
                    a.walk_axis = (-a.walk_axis[0], -a.walk_axis[1])
                    a.h = math.atan2(a.walk_axis[1], a.walk_axis[0])
                    a.walk_phase = lo + ((a.walk_phase - hi) % span_len)
                a.x += a.walk_axis[0] * a.v * dt
                a.y += a.walk_axis[1] * a.v * dt
                continue

            if a.lane_id is None:
                continue
            ln = g.lanes[a.lane_id]
            # Handle cut-in state machine
            if a.cut_in_state == "armed":
                d_ego = math.hypot(a.x - ego_x, a.y - ego_y)
                if d_ego < a.cut_in_trigger_d and abs(ego_v) > 2.0:
                    a.cut_in_state = "active"
            if a.cut_in_state == "active":
                diff = a.cut_in_target_lat - a.lat
                lat_step = np.clip(diff, -1.25 * dt, 1.25 * dt)
                a.lat += float(lat_step)
                if abs(a.cut_in_target_lat - a.lat) < 0.05:
                    a.cut_in_state = "done"

            # IDM-lite car-following + signal compliance for dynamic traffic
            v_des = 0.0 if t < a.pause_until_t else a.target_v
            # Check red/yellow signals ahead
            seg = g.tmap.segments[a.seg_id]
            for st in seg.stops:
                d_stop = st["s"] - a.s - a.length * 0.5
                if 0.0 < d_stop < 28.0:
                    jn = g.jn_meta[st["junction"]]
                    axis = 0 if abs(math.cos(ln.heading_theta_at(min(a.s, ln.length)))) > 0.7 else 1
                    ph = signal_state_gt(jn, axis, t_sig)
                    if ph in (0, 1) and d_stop < 18.0:
                        v_des = min(v_des, max(0.0, (d_stop - 1.5) * 0.45))

            # Check ego or ahead actor in same lane / junction conflict zone
            ax_u, ax_v = math.cos(a.h), math.sin(a.h)
            min_gap = 100.0
            rx, ry = ego_x - a.x, ego_y - a.y
            fwd_e = rx * ax_u + ry * ax_v
            lat_e = -rx * ax_v + ry * ax_u
            if 0.0 < fwd_e < 36.0 and abs(lat_e) < (a.width + EGO_WIDTH) * 0.65:
                min_gap = min(min_gap, fwd_e - (a.length + EGO_LENGTH) * 0.5)
            for b in self.actors:
                if b.id == a.id or not b.collidable:
                    continue
                bx, by = b.x - a.x, b.y - a.y
                fwd_b = bx * ax_u + by * ax_v
                lat_b = -bx * ax_v + by * ax_u
                if 0.0 < fwd_b < 30.0 and abs(lat_b) < (a.width + b.width) * 0.55:
                    min_gap = min(min_gap, fwd_b - (a.length + b.length) * 0.5)
            if min_gap < 18.0:
                v_des = min(v_des, max(0.0, (min_gap - 3.5) * 0.55))

            dv = np.clip(v_des - a.v, -5.5 * dt, 2.0 * dt)
            a.v = max(0.0, float(a.v + dv))
            a.s += a.v * dt
            if a.s >= ln.length:
                nlid = g.next_lane.get(ln.id)
                if nlid is not None:
                    a.s -= ln.length
                    a.lane_id = nlid
                    a.seg_id = g.lane_seg[nlid]
                    ln = g.lanes[nlid]
                else:
                    p_wrap = ln.position(2.0, a.lat)
                    if math.hypot(p_wrap[0] - ego_x, p_wrap[1] - ego_y) > 40.0:
                        a.s = 2.0
                    else:
                        a.s = ln.length - 0.5
                        a.v = 0.0
            pos = ln.position(min(a.s, ln.length), a.lat)
            a.x, a.y = float(pos[0]), float(pos[1])
            a.h = float(ln.heading_theta_at(min(a.s, ln.length)))


def synthesize_sensors(world: WorldSim, ego_x: float, ego_y: float, ego_h: float, t: float,
                       cam, rng: np.random.Generator,
                       frame_buf: np.ndarray | None = None) -> tuple[np.ndarray, list[dict], np.ndarray, str | None, float | None]:
    """Generate 720-ray normalized LiDAR, camera detections + signal BGR image, and GT front signal state."""
    ang_world = ego_h + np.arange(LIDAR_RAYS, dtype=float) * (2.0 * math.pi / LIDAR_RAYS)
    dx, dy = np.cos(ang_world), np.sin(ang_world)
    near_actors = [a for a in world.actors if math.hypot(a.x - ego_x, a.y - ego_y) < LIDAR_RANGE_M + 8.0]
    ranges = _ray_boxes_intersect(ego_x, ego_y, dx, dy, near_actors, LIDAR_RANGE_M)
    noisy = np.where(ranges < LIDAR_RANGE_M - 0.1,
                     np.clip(ranges + rng.normal(0.0, 0.02, size=LIDAR_RAYS), 0.1, LIDAR_RANGE_M),
                     LIDAR_RANGE_M)
    lidar_norm = noisy / LIDAR_RANGE_M

    # Synthetic camera frame (only non-zero where visible facing signals project)
    if frame_buf is None:
        frame = np.zeros((CAM_H, CAM_W, 3), dtype=np.uint8)
    else:
        frame_buf.fill(0)
        frame = frame_buf
    dets: list[dict] = []
    ch, sh = math.cos(ego_h), math.sin(ego_h)

    # Actor projections sorted nearest-first for simple azimuth occlusion
    cands: list[tuple[float, Actor, list[float], float, float]] = []
    for a in world.actors:
        if not a.detectable_cam:
            continue
        rx, ry = a.x - ego_x, a.y - ego_y
        dist = math.hypot(rx, ry)
        if dist > 88.0 or dist < 0.8:
            continue
        ex, ey = rx * ch + ry * sh, -rx * sh + ry * ch
        if ex < 1.2:
            continue
        ca, sa = math.cos(a.h - ego_h), math.sin(a.h - ego_h)
        corners = []
        for sx in (-0.5 * a.length, 0.5 * a.length):
            for sy in (-0.5 * a.width, 0.5 * a.width):
                px = ex + sx * ca - sy * sa
                py = ey + sx * sa + sy * ca
                corners.append([px, py, 0.0])
                corners.append([px, py, a.height])
        uv = cam.project_ego(np.asarray(corners, dtype=float))
        if np.isnan(uv).any():
            continue
        u0, v0 = float(np.min(uv[:, 0])), float(np.min(uv[:, 1]))
        u1, v1 = float(np.max(uv[:, 0])), float(np.max(uv[:, 1]))
        u0c, u1c = max(0.0, u0), min(float(CAM_W - 1), u1)
        v0c, v1c = max(0.0, v0), min(float(CAM_H - 1), v1)
        if u1c - u0c < 6.0 or v1c - v0c < 8.0:
            continue
        cands.append((dist, a, [u0c, v0c, u1c, v1c], u0c, u1c))

    cands.sort(key=lambda item: item[0])
    occluded_spans: list[tuple[float, float]] = []
    for dist, a, bbox, u0c, u1c in cands:
        # Drop if >75% horizontally overlapped by closer vehicles/trucks
        w_box = max(u1c - u0c, 1.0)
        covered = sum(max(0.0, min(u1c, b1) - max(u0c, b0)) for b0, b1 in occluded_spans)
        if covered / w_box > 0.78:
            continue
        if a.kind in ("vehicle", "parked"):
            occluded_spans.append((u0c, u1c))
        jit = rng.uniform(-1.5, 1.5, size=4)
        bx = [float(np.clip(bbox[0] + jit[0], 0, CAM_W - 2)), float(np.clip(bbox[1] + jit[1], 0, CAM_H - 2)),
              float(np.clip(bbox[2] + jit[2], 1, CAM_W - 1)), float(np.clip(bbox[3] + jit[3], 1, CAM_H - 1))]
        if bx[2] <= bx[0] + 2 or bx[3] <= bx[1] + 2:
            continue
        conf = float(np.clip(0.94 - 0.004 * dist + rng.normal(0.0, 0.02), 0.45, 0.98))
        dets.append({"class": a.cls_name, "category": category_of(a.cls_name),
                     "confidence": round(conf, 3), "track_id": a.id, "bbox": [round(v, 1) for v in bx]})

    # Signal heads along the whole map facing ego within 88 m
    t_sig = t + world.t_offset
    nearest_sig_gt: str | None = None
    nearest_sig_d: float | None = None
    head_tid = 20000
    for sdict in world.graph.data["segments"]:
        for st in sdict.get("stops", []):
            jn = world.graph.jn_meta[st["junction"]]
            seg = world.graph.tmap.segments[sdict["id"]]
            ln = seg.lanes[0]
            axis = 0 if abs(math.cos(ln.heading_theta_at(0.0))) > 0.7 else 1
            dir_u = np.array([math.cos(ln.heading_theta_at(0.0)), math.sin(ln.heading_theta_at(0.0))])
            facing = float(dir_u[0] * ch + dir_u[1] * sh) > 0.35
            ph = signal_state_gt(jn, axis, t_sig)
            ph_name = ("red", "yellow", "green")[ph]
            for h_idx, hx_w in enumerate(st.get("heads", [])):
                head_tid += 1
                rx, ry = hx_w[0] - ego_x, hx_w[1] - ego_y
                dist = math.hypot(rx, ry)
                if dist > 88.0 or not facing:
                    continue
                ex, ey = rx * ch + ry * sh, -rx * sh + ry * ch
                if ex < 3.0:
                    continue
                if nearest_sig_d is None or dist < nearest_sig_d:
                    nearest_sig_d = dist
                    nearest_sig_gt = ph_name
                pts3 = np.array([
                    [ex, ey - 0.18, hx_w[2] - 0.45],
                    [ex, ey + 0.18, hx_w[2] + 0.45],
                ])
                uv = cam.project_ego(pts3)
                if np.isnan(uv).any():
                    continue
                u0, v0 = float(min(uv[:, 0])), float(min(uv[:, 1]))
                u1, v1 = float(max(uv[:, 0])), float(max(uv[:, 1]))
                if u1 < 4 or u0 > CAM_W - 4 or v1 < 4 or v0 > CAM_H - 4:
                    continue
                bx = [max(0.0, u0 - 3.0), max(0.0, v0 - 3.0), min(float(CAM_W - 1), u1 + 3.0), min(float(CAM_H - 1), v1 + 3.0)]
                _draw_signal_lamp(frame, bx, ph)
                dets.append({"class": "traffic light", "category": category_of("traffic light"),
                             "confidence": 0.89, "track_id": head_tid + h_idx,
                             "bbox": [round(v, 1) for v in bx]})

    return lidar_norm, dets, frame, nearest_sig_gt, nearest_sig_d


def _swept_path_hazard_dist(world: WorldSim, ego_x: float, ego_y: float, ego_h: float,
                            path_ego: np.ndarray | None, stop_horizon: float) -> float | None:
    """Ground-truth closest obstacle intersecting the car's swept polyline corridor within stop_horizon."""
    half_w = EGO_WIDTH * 0.5 + 0.35
    if path_ego is not None and len(path_ego) >= 2:
        pts_e = np.asarray(path_ego, dtype=float)
        dists = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts_e, axis=0).T))])
        mask = dists <= stop_horizon + 3.0
        pts_e = pts_e[mask] if mask.any() else pts_e[:2]
    else:
        pts_e = np.column_stack([np.linspace(0.0, stop_horizon, 12), np.zeros(12)])

    ch, sh = math.cos(ego_h), math.sin(ego_h)
    best: float | None = None
    for a in world.actors:
        if not a.collidable:
            continue
        rx, ry = a.x - ego_x, a.y - ego_y
        half_diag = 0.5 * math.hypot(a.length, a.width)
        if math.hypot(rx, ry) > stop_horizon + half_diag + EGO_LENGTH * 0.5 + 3.0:
            continue
        ex, ey = rx * ch + ry * sh, -rx * sh + ry * ch
        if ex < -a.length * 0.5:
            continue
        # Closest point from actor bounding radius onto swept centerline segments
        r_obj = 0.5 * a.width
        min_lat = float("inf")
        min_s = float("inf")
        s_acc = 0.0
        for k in range(len(pts_e) - 1):
            ax_, ay_ = pts_e[k]
            bx_, by_ = pts_e[k + 1]
            vx, vy = bx_ - ax_, by_ - ay_
            l2 = vx * vx + vy * vy
            if l2 < 1e-8:
                continue
            t = max(0.0, min(1.0, ((ex - ax_) * vx + (ey - ay_) * vy) / l2))
            px, py = ax_ + vx * t, ay_ + vy * t
            lat = math.hypot(ex - px, ey - py)
            if lat < min_lat:
                min_lat = lat
                min_s = s_acc + math.sqrt(l2) * t
            s_acc += math.sqrt(l2)
        front_gap = max(0.0, min_s - (EGO_LENGTH * 0.5 + a.length * 0.5))
        if min_lat <= half_w + r_obj and front_gap <= stop_horizon:
            if best is None or front_gap < best:
                best = front_gap
    return best


def _route_lateral_error(route_arr: np.ndarray, x: float, y: float) -> tuple[float, float]:
    """Vectorized nearest perpendicular distance and longitudinal progress ratio to the GT route polyline."""
    if len(route_arr) < 2:
        return 0.0, 0.0
    a = route_arr[:-1]
    v = route_arr[1:] - a
    l2 = np.sum(v * v, axis=1)
    safe_l2 = np.where(l2 > 1e-8, l2, 1.0)
    dx = x - a[:, 0]
    dy = y - a[:, 1]
    t = np.clip((dx * v[:, 0] + dy * v[:, 1]) / safe_l2, 0.0, 1.0)
    px = a[:, 0] + v[:, 0] * t
    py = a[:, 1] + v[:, 1] * t
    d = np.hypot(x - px, y - py)
    d = np.where(l2 > 1e-8, d, float("inf"))
    best_idx = int(np.argmin(d))
    return float(d[best_idx]), best_idx / max(len(route_arr) - 1, 1)


def generate_scenarios(graph: CityGraph, n_runs: int = 220, seed_offset: int = 0) -> list[ScenarioSpec]:
    """Generate stratified seeded routes covering every road segment, junction type, and direction."""
    specs: list[ScenarioSpec] = []
    archetypes = ("mixed", "traffic", "pedestrian", "cut_in", "parked", "stopped")
    # Build deterministic coverage queue of all 72 segments (each as start and as dest)
    all_segs = list(graph.all_seg_ids)
    straight_segs = list(graph.straight_seg_ids)

    # Pre-index segments touching each junction control type
    by_ctrl: dict[str, list[str]] = {"signal": [], "stop": [], "give_way": [], "roundabout": [], "priority": []}
    for sid in all_segs:
        for c in graph.seg_meta[sid].get("controls", []):
            ct = c["control"]
            if ct in by_ctrl and sid not in by_ctrl[ct]:
                by_ctrl[ct].append(sid)

    ctrl_order = ("signal", "stop", "give_way", "roundabout", "priority")

    for i in range(n_runs):
        seed = seed_offset + i
        rng = np.random.default_rng(seed)
        arch = archetypes[i % len(archetypes)]

        # Phase 1 of queue: guarantee EVERY one of the 72 segments is exercised as start (i < 72)
        forced_start = all_segs[i] if i < len(all_segs) else None
        forced_dest = straight_segs[(i - len(all_segs)) % len(straight_segs)] if len(all_segs) <= i < 2 * len(all_segs) else None
        target_ctrl = ctrl_order[i % len(ctrl_order)]

        # Rank destination candidates closest-first when forcing a specific start segment
        near_dests = straight_segs
        if forced_start is not None:
            sp_ln = graph.tmap.segments[forced_start].lanes[0]
            p_start = sp_ln.position(sp_ln.length * 0.5, 0.0)
            near_dests = sorted(
                [ds for ds in straight_segs if ds != forced_start],
                key=lambda ds: float(np.hypot(*(graph.tmap.segments[ds].lanes[0].position(15.0, 0.0) - p_start))),
            )

        planned = None
        for _attempt in range(50):
            s_sid = forced_start if forced_start is not None else str(rng.choice(all_segs))
            s_seg = graph.tmap.segments[s_sid]
            s_ln = s_seg.lanes[int(rng.integers(0, len(s_seg.lanes)))]
            if s_ln.length < 15.0:
                continue
            s0 = float(rng.uniform(4.0, max(5.0, min(s_ln.length - 8.0, s_ln.length * 0.4))))

            if forced_start is not None:
                d_sid = near_dests[_attempt % min(12, len(near_dests))]
            elif forced_dest and _attempt < 20 and forced_dest != s_sid:
                d_sid = forced_dest
            elif by_ctrl[target_ctrl] and _attempt < 15:
                d_sid = str(rng.choice(by_ctrl[target_ctrl]))
            else:
                d_sid = str(rng.choice(straight_segs))
            if d_sid == s_sid:
                continue
            d_seg = graph.tmap.segments[d_sid]
            d_ln = d_seg.lanes[0]  # kerb lane arrival
            if d_ln.length < 25.0:
                continue
            s_dest = float(rng.uniform(12.0, d_ln.length - 10.0))

            res = graph.plan_route(s_ln.id, s0, d_ln.id, s_dest, route_id=f"r_{seed}")
            if res is None:
                continue
            route, pts, jtypes = res
            rlen = float(sum(np.hypot(*(pts[k + 1] - pts[k])) for k in range(len(pts) - 1))) if len(pts) > 1 else 0.0
            max_len = 520.0 if _attempt < 25 else 950.0
            if len(pts) < 12 or rlen < 60.0 or rlen > max_len or len(route["legs"]) > 10:
                continue
            segs_touched = list(dict.fromkeys(leg["seg"] for leg in route["legs"]))
            dirs = list(dict.fromkeys(graph.seg_direction(sid) for sid in segs_touched))
            planned = ScenarioSpec(
                seed=seed, archetype=arch,
                start_seg=s_sid, start_lane=s_ln.id, start_s=s0,
                dest_seg=d_sid, dest_lane=d_ln.id, dest_s=s_dest,
                set_kmh=float(rng.choice([30.0, 35.0, 40.0, 45.0])),
                route=route, route_pts=pts, route_length_m=round(rlen, 1),
                junction_types=jtypes, directions=dirs,
                segments_touched=segs_touched,
            )
            break
        if planned is None:
            raise RuntimeError(f"Failed to synthesize valid connected route for seed={seed}")
        specs.append(planned)
    return specs


def advance_ego(x, y, h, v, steer, acc, gear, requested, steer_cmd, tb):
    """Three 60 Hz browser physics steps per sensor packet. Assumes no gearbox torque cut."""
    dt = DT / 3
    target = steer_cmd * EGO_MAX_STEER_RAD
    rate = EGO_STEER_RATE * dt
    for _ in range(3):
        if requested != gear and abs(v) <= 0.3:
            gear, v, acc = requested, 0.0, 0.0
        steer += max(-rate, min(rate, (target - steer) * dt * 9))
        speed = abs(v)
        drive = 0.0
        if tb > 0 and gear == "D":
            drive = tb * min(EGO_DRIVE_ACCEL, 160 / max(speed, 1)) * max(0, 1 - speed / 76)
        elif tb > 0 and gear == "R":
            drive = -tb * 2.2 * max(0, 1 - speed / 3.6)
        brake = EGO_BRAKE_DECEL * (-tb if tb < 0 else float(gear == "P"))
        force = drive - ((v > 0) - (v < 0)) * (brake + 0.12 + 0.00045 * v * v)
        if speed <= 0.05 and drive == 0:
            force = v = 0.0
        acc += (force - acc) * dt * 10
        v = min(0.0, v + acc * dt) if gear == "R" else max(0.0, v + acc * dt)
        limit = 8.3 / max(v * v, 1e-3)
        curvature = max(-limit, min(limit, math.tan(steer) / EGO_WHEELBASE))
        h = _wrap(h + v * curvature * dt)
        x += v * math.cos(h) * dt
        y += v * math.sin(h) * dt
    return x, y, h, v, steer, acc, gear


def run_scenario(spec: ScenarioSpec, graph: CityGraph, tmp_dir: Path,
                 max_sim_s: float | None = None) -> dict:
    """Execute one closed-loop run through the real ThreeJsAISession pipeline."""
    if max_sim_s is None:
        max_sim_s = max(90.0, spec.route_length_m / 2.2 + 55.0)
    rng = np.random.default_rng(spec.seed + 100000)
    world = WorldSim(graph, spec, rng)

    s_ln = graph.lanes[spec.start_lane]
    p0 = s_ln.position(spec.start_s, 0.0)
    ego_x, ego_y = float(p0[0]), float(p0[1])
    ego_h = float(s_ln.heading_theta_at(spec.start_s))
    ego_v = 0.0
    ego_steer = 0.0
    prev_a = acc = steer_cmd = tb_cmd = 0.0
    gear = "D"

    dest_ln = graph.lanes[spec.dest_lane]
    dest_xy = dest_ln.position(spec.dest_s, 0.0)

    hello = {
        "map": graph.data,
        "camera": {"width": CAM_W, "height": CAM_H, "hfov_deg": CAM_HFOV, "vfov_deg": CAM_VFOV,
                   "height_m": CAM_HEIGHT_M, "forward_m": CAM_FWD_M},
        "vehicle": {"max_steer_deg": math.degrees(EGO_MAX_STEER_RAD), "wheelbase_m": EGO_WHEELBASE},
        "set_kmh": spec.set_kmh,
    }

    current_frame = np.zeros((CAM_H, CAM_W, 3), dtype=np.uint8)
    perc_stub = _StubPerception(CAM_W, CAM_H)

    rows: list[dict] = []
    events: list[dict] = []
    step_latencies_ms: list[float] = []
    jerks_non_aeb: list[float] = []
    moving_jerks_non_aeb: list[float] = []
    all_jerks: list[float] = []
    lat_errors: list[float] = []
    moving_lat_errors: list[float] = []
    steers: list[float] = []

    false_aeb_ticks = 0
    false_aeb_episodes = 0
    in_false_aeb = False
    missed_aeb_ticks = 0
    missed_aeb_episodes = 0
    missed_aeb_moving_forward = 0
    missed_aeb_stopped_rear_or_side = 0
    in_missed_aeb = False
    aeb_ticks = 0
    stuck_unjustified_s = 0.0
    max_stuck_unjustified_s = 0.0
    collision = False
    ego_caused_collision = False
    collision_detail = collision_pose = None
    arrived = False
    max_route_prog = 0.0

    n_steps = int(max_sim_s / DT)
    with contextlib.ExitStack() as stack:
        stack.enter_context(mock.patch.object(tb, "PerceptionClient", return_value=perc_stub))
        stack.enter_context(mock.patch.object(tb, "RECORDINGS_DIR", tmp_dir))
        stack.enter_context(mock.patch.object(tb.cv2, "imdecode", side_effect=lambda *a, **k: current_frame))
        session = tb.ThreeJsAISession(hello)

        t = 0.0
        for seq in range(1, n_steps + 1):
            t = seq * DT
            lidar_norm, dets, _, sig_gt, sig_d = synthesize_sensors(
                world, ego_x, ego_y, ego_h, t, session.cam, rng, frame_buf=current_frame
            )
            perc_stub.next_dets = dets

            meta = {
                "seq": seq,
                "t": round(t, 3),
                "mode": "AUTOPILOT",
                "set_kmh": spec.set_kmh,
                "pose": {"x": round(ego_x, 4), "z": round(-ego_y, 4), "h": round(ego_h, 5),
                         "v": round(ego_v, 4), "steer": round(ego_steer, 5)},
                "vehicle": {"gear": gear},
                "driver": {"steer_cmd": steer_cmd, "tb_cmd": tb_cmd,
                           "indicator_left": False, "indicator_right": False},
                "cmd": {"route": spec.route},
                "lidar": np.round(lidar_norm, 4).tolist(),
            }

            tp0 = time.perf_counter()
            reply = session.step(meta, b"x")
            step_ms = (time.perf_counter() - tp0) * 1000.0
            step_latencies_ms.append(step_ms)

            act = reply.get("action") or {"steer": 0.0, "throttleBrake": 0.0, "gear": "D"}
            dbg = reply.get("decision") or {}
            sig_rep = reply.get("signal") or {}
            nav_rep = reply.get("nav") or {}
            turn_rep = reply.get("turn") or {}
            rec_rep = reply.get("recovery") or {}

            # Dynamics step matching web/src/three/dynamics.ts
            v_old = ego_v
            steer_cmd = float(np.clip(act.get("steer", 0.0), -1, 1))
            tb_cmd = float(np.clip(act.get("throttleBrake", 0.0), -1, 1))
            ego_x, ego_y, ego_h, ego_v, ego_steer, acc, gear = advance_ego(
                ego_x, ego_y, ego_h, ego_v, ego_steer, acc, gear, act.get("gear", "D"), steer_cmd, tb_cmd)

            # Kinematics metrics (skip transient tick 1)
            a_inst = (ego_v - v_old) / DT
            jerk = abs((a_inst - prev_a) / DT) if seq > 2 else 0.0
            prev_a = a_inst
            is_aeb = bool(dbg.get("aeb")) or (dbg.get("state") == "AEB")
            if seq > 2:
                all_jerks.append(jerk)
                if not is_aeb:
                    jerks_non_aeb.append(jerk)
            steers.append(ego_steer)

            # Lateral error against route polyline
            route_err, prog = _route_lateral_error(world.route_arr, ego_x, ego_y)
            max_route_prog = max(max_route_prog, prog)
            lane_off = (reply.get("lane") or {}).get("lateral_offset_m")
            lat_err = abs(float(lane_off)) if lane_off is not None else route_err
            lat_errors.append(lat_err)
            if v_old > 0.3 or ego_v > 0.3:
                moving_lat_errors.append(lat_err)
                if seq > 2 and not is_aeb:
                    moving_jerks_non_aeb.append(jerk)

            # Advance traffic / VRUs
            world.step(DT, t, ego_x, ego_y, ego_h, ego_v)

            # Check GT collisions
            hit_actor = None
            for a in world.actors:
                if not a.collidable:
                    continue
                if _obb_overlap(ego_x, ego_y, ego_h, EGO_LENGTH, EGO_WIDTH,
                                a.x, a.y, a.h, a.length, a.width):
                    hit_actor = a
                    break

            # GT False AEB & Missed AEB scoring
            stop_d = float(dbg.get("stopping_distance_m") or session.baseline.stopping_distance(abs(ego_v)))
            path_pts = reply.get("path")
            gt_gap = _swept_path_hazard_dist(world, ego_x, ego_y, ego_h, path_pts, stop_d + 2.0)

            if is_aeb:
                aeb_ticks += 1
                if gt_gap is None:
                    false_aeb_ticks += 1
                    if not in_false_aeb:
                        false_aeb_episodes += 1
                        in_false_aeb = True
                else:
                    in_false_aeb = False
            else:
                in_false_aeb = False

            critical_no_aeb = (not is_aeb) and (
                (hit_actor is not None) or (gt_gap is not None and gt_gap < 2.2 and ego_v > 2.5)
            )
            if critical_no_aeb:
                missed_aeb_ticks += 1
                if not in_missed_aeb:
                    missed_aeb_episodes += 1
                    in_missed_aeb = True
                    if ego_v <= 0.25 and hit_actor is not None:
                        missed_aeb_stopped_rear_or_side += 1
                    else:
                        missed_aeb_moving_forward += 1
            else:
                in_missed_aeb = False

            # Valid stop reason check for stuck > 30 s
            valid_wait = (
                sig_gt in ("red", "yellow") and sig_d is not None and sig_d < 30.0
            ) or (gt_gap is not None and gt_gap < 20.0) or (
                _swept_path_hazard_dist(world, ego_x, ego_y, ego_h, path_pts, 18.0) is not None
            )
            if abs(ego_v) < 0.3 and not valid_wait:
                stuck_unjustified_s += DT
                max_stuck_unjustified_s = max(max_stuck_unjustified_s, stuck_unjustified_s)
            else:
                stuck_unjustified_s = 0.0

            # Log row compatible with scripts/threejs_autopilot_eval.py summarize()
            ped_gaps = [
                math.hypot(a.x - ego_x, a.y - ego_y)
                for a in world.actors if a.kind == "pedestrian" and math.hypot(a.x - ego_x, a.y - ego_y) < 35.0
            ]
            rows.append({
                "t": round(t, 3), "x": round(ego_x, 2), "z": round(-ego_y, 2), "v": round(ego_v, 3),
                "mode": "AUTOPILOT", "off": lane_off, "gap": round(gt_gap, 2) if gt_gap is not None else None,
                "age": reply.get("perception_age_s"), "rtt": round(step_ms, 2),
                "sig": sig_rep.get("state"), "sigGt": sig_gt, "sigD": round(sig_d, 2) if sig_d is not None else None,
                "state": dbg.get("state", "NONE"),
                "alerts": [al["code"] for al in reply.get("alerts", [])],
                "turn": f"{turn_rep.get('direction')}:{turn_rep.get('state')}" if turn_rep.get("state") not in (None, "idle") else None,
                "rec": rec_rep.get("state") if rec_rep.get("active") else None,
                "recWhy": rec_rep.get("reason"),
                "gear": gear,
                "laneId": (reply.get("lane") or {}).get("lane_id"),
                "pedGap": round(min(ped_gaps), 2) if ped_gaps else None,
                "pedVis": 1 if ped_gaps else 0,
                "pedDet": sum(1 for o in reply.get("objects", []) if o.get("category") == "vru" or o.get("class") == "person"),
            })

            if hit_actor is not None:
                collision = True
                ego_caused_collision = abs(ego_v) > 0.25 or hit_actor.kind in ("parked", "pedestrian", "wall")
                dx, dy = hit_actor.x - ego_x, hit_actor.y - ego_y
                collision_pose = {
                    "ego_speed_mps": round(ego_v, 3),
                    "actor_forward_m": round(dx * math.cos(ego_h) + dy * math.sin(ego_h), 3),
                    "actor_left_m": round(dy * math.cos(ego_h) - dx * math.sin(ego_h), 3),
                    "state": dbg.get("state"),
                }
                collision_detail = f"{hit_actor.kind}:{hit_actor.cls_name} at t={t:.2f}s"
                events.append({"kind": "collision", "t": round(t, 2), "detail": collision_detail})
                break

            dist_to_dest = float(np.hypot(*(dest_xy - np.array([ego_x, ego_y]))))
            if nav_rep.get("state") == "arrived" or (dist_to_dest < 5.5 and max_route_prog > 0.85):
                arrived = True
                break

    # Steering reversals with 0.02 rad (~1.15 deg) hysteresis deadband
    reversals = 0
    if len(steers) >= 3:
        last_ext = steers[0]
        trend = 0
        deadband = 0.02
        for st_val in steers[1:]:
            if trend == 0:
                if st_val - last_ext >= deadband:
                    trend = 1
                    last_ext = st_val
                elif last_ext - st_val >= deadband:
                    trend = -1
                    last_ext = st_val
            elif trend == 1:
                if st_val > last_ext:
                    last_ext = st_val
                elif last_ext - st_val >= deadband:
                    reversals += 1
                    trend = -1
                    last_ext = st_val
            else:
                if st_val < last_ext:
                    last_ext = st_val
                elif st_val - last_ext >= deadband:
                    reversals += 1
                    trend = 1
                    last_ext = st_val

    log = {"rows": rows, "events": events}
    eval_summary = summarize_eval_log(
        f"seed_{spec.seed}_{spec.archetype}",
        log,
        {"fps": 20.0, "frameCpuMs": float(np.mean(step_latencies_ms)) if step_latencies_ms else 0.0,
         "aiReadbackMs": 0.0, "aiJpegMs": 0.0, "lidarMs": 0.0},
        {"latest": {"perception": {"fps": 20.0, "inference_ms": 0.0}}, "sent": len(rows), "recv": len(rows), "dropped": 0},
    )
    dist_km = max(eval_summary["distance_m"] / 1000.0, 1e-4)
    return {
        "seed": spec.seed,
        "archetype": spec.archetype,
        "start_seg": spec.start_seg,
        "dest_seg": spec.dest_seg,
        "segments_touched": spec.segments_touched,
        "junction_types": spec.junction_types,
        "directions": spec.directions,
        "route_completed": arrived and not collision,
        "route_progress": round(max_route_prog * 100.0, 1),
        "collision": collision,
        "ego_caused_collision": ego_caused_collision,
        "collision_detail": collision_detail,
        "collision_pose": collision_pose,
        "false_aeb_episodes": false_aeb_episodes,
        "false_aeb_ticks": false_aeb_ticks,
        "missed_aeb_episodes": missed_aeb_episodes,
        "missed_aeb_ticks": missed_aeb_ticks,
        "missed_aeb_moving_forward": missed_aeb_moving_forward,
        "missed_aeb_stopped_rear_or_side": missed_aeb_stopped_rear_or_side,
        "aeb_ticks": aeb_ticks,
        "stuck_over_30s": max_stuck_unjustified_s > 30.0,
        "max_stuck_unjustified_s": round(max_stuck_unjustified_s, 1),
        "max_jerk_mps3": round(max(all_jerks), 3) if all_jerks else 0.0,
        "max_non_aeb_jerk_mps3": round(max(jerks_non_aeb), 3) if jerks_non_aeb else 0.0,
        "pct_ticks_jerk_le_2_5": round(
            100.0 * sum(j <= 2.5 for j in jerks_non_aeb) / max(len(jerks_non_aeb), 1), 2
        ),
        "non_aeb_jerk_ticks": len(jerks_non_aeb),
        "non_aeb_jerk_ok_ticks": sum(j <= 2.5 for j in jerks_non_aeb),
        "moving_jerk_ticks": len(moving_jerks_non_aeb),
        "moving_jerk_ok_ticks": sum(j <= 2.5 for j in moving_jerks_non_aeb),
        "moving_max_non_aeb_jerk_mps3": round(max(moving_jerks_non_aeb), 3) if moving_jerks_non_aeb else 0.0,
        "moving_lat_error_sum": round(float(sum(moving_lat_errors)), 4),
        "moving_lat_error_count": len(moving_lat_errors),
        "moving_mean_lateral_error_m": round(float(np.mean(moving_lat_errors)), 3) if moving_lat_errors else 0.0,
        "moving_p95_lateral_error_m": round(float(np.percentile(moving_lat_errors, 95)), 3) if moving_lat_errors else 0.0,
        "mean_lateral_error_m": round(float(np.mean(lat_errors)), 3) if lat_errors else 0.0,
        "p95_lateral_error_m": round(float(np.percentile(lat_errors, 95)), 3) if lat_errors else 0.0,
        "steering_reversals": reversals,
        "steering_reversals_per_km": round(reversals / dist_km, 1),
        "distance_m": eval_summary["distance_m"],
        "sim_time_s": eval_summary["sim_time_s"],
        "latency_p95_ms": round(float(np.percentile(step_latencies_ms, 95)), 2) if step_latencies_ms else 0.0,
        "latency_mean_ms": round(float(np.mean(step_latencies_ms)), 2) if step_latencies_ms else 0.0,
        "eval_summary": {k: eval_summary[k] for k in ("decision_states", "red_light_violations", "min_gap_to_vehicle_ahead_m")},
    }


def aggregate_results(results: list[dict], graph: CityGraph) -> dict:
    n = len(results)
    seg_cov = sorted({s for r in results for s in r["segments_touched"]})
    dir_cov = sorted({d for r in results for d in r["directions"]})
    jn_cov = sorted({j for r in results for j in r["junction_types"]})

    total_non_aeb = sum(r["non_aeb_jerk_ticks"] for r in results)
    ok_non_aeb = sum(r["non_aeb_jerk_ok_ticks"] for r in results)
    mov_non_aeb = sum(r.get("moving_jerk_ticks", 0) for r in results)
    mov_ok = sum(r.get("moving_jerk_ok_ticks", 0) for r in results)
    mov_lat_sum = sum(r.get("moving_lat_error_sum", 0.0) for r in results)
    mov_lat_cnt = sum(r.get("moving_lat_error_count", 0) for r in results)
    total_km = sum(r["distance_m"] for r in results) / 1000.0
    total_rev = sum(r["steering_reversals"] for r in results)

    return {
        "runs": n,
        "coverage": {
            "segments_covered": len(seg_cov),
            "segments_total": len(graph.all_seg_ids),
            "missing_segments": sorted(set(graph.all_seg_ids) - set(seg_cov)),
            "junction_types_covered": jn_cov,
            "directions_covered": dir_cov,
        },
        "metrics": {
            "collisions_total": sum(1 for r in results if r["collision"]),
            "collisions_caused_by_ego": sum(1 for r in results if r["ego_caused_collision"]),
            "false_aeb_episodes": sum(r["false_aeb_episodes"] for r in results),
            "false_aeb_ticks": sum(r["false_aeb_ticks"] for r in results),
            "missed_aeb_episodes": sum(r["missed_aeb_episodes"] for r in results),
            "missed_aeb_ticks": sum(r["missed_aeb_ticks"] for r in results),
            "missed_aeb_moving_forward": sum(r.get("missed_aeb_moving_forward", 0) for r in results),
            "missed_aeb_stopped_rear_or_side": sum(r.get("missed_aeb_stopped_rear_or_side", 0) for r in results),
            "stuck_over_30s_count": sum(1 for r in results if r["stuck_over_30s"]),
            "route_completion_pct": round(100.0 * sum(1 for r in results if r["route_completed"]) / max(n, 1), 2),
            "mean_route_progress_pct": round(float(np.mean([r["route_progress"] for r in results])), 2) if n else 0.0,
            "max_jerk_mps3": round(max((r["max_jerk_mps3"] for r in results), default=0.0), 3),
            "max_non_aeb_jerk_mps3": round(max((r["max_non_aeb_jerk_mps3"] for r in results), default=0.0), 3),
            "pct_ticks_jerk_le_2_5": round(100.0 * ok_non_aeb / max(total_non_aeb, 1), 2),
            "moving_pct_ticks_jerk_le_2_5": round(100.0 * mov_ok / max(mov_non_aeb, 1), 2),
            "moving_max_non_aeb_jerk_mps3": round(max((r.get("moving_max_non_aeb_jerk_mps3", 0.0) for r in results), default=0.0), 3),
            "moving_mean_lateral_error_m": round(mov_lat_sum / max(mov_lat_cnt, 1), 3),
            "moving_p95_lateral_error_m": round(float(np.percentile([r.get("moving_p95_lateral_error_m", 0.0) for r in results], 95)), 3) if n else 0.0,
            "mean_lateral_error_m": round(float(np.mean([r["mean_lateral_error_m"] for r in results])), 3) if n else 0.0,
            "p95_lateral_error_m": round(float(np.percentile([r["p95_lateral_error_m"] for r in results], 95)), 3) if n else 0.0,
            "steering_reversals_total": total_rev,
            "steering_reversals_per_km": round(total_rev / max(total_km, 1e-4), 1),
            "control_loop_latency_p95_ms": round(float(np.percentile([r["latency_p95_ms"] for r in results], 95)), 2) if n else 0.0,
            "total_distance_km": round(total_km, 2),
        },
        "failing_seeds": [
            {"seed": r["seed"], "archetype": r["archetype"],
             "collision": r["collision_detail"], "stuck": r["stuck_over_30s"],
             "completed": r["route_completed"], "false_aeb": r["false_aeb_episodes"],
             "missed_aeb": r["missed_aeb_episodes"]}
            for r in results
            if not r["route_completed"] or r["collision"] or r["stuck_over_30s"] or r["false_aeb_episodes"] or r["missed_aeb_episodes"]
        ],
    }


_WORKER_GRAPH: CityGraph | None = None
_WORKER_TMP: Path | None = None


def _init_worker(tmp_root: str) -> None:
    global _WORKER_GRAPH, _WORKER_TMP
    _WORKER_GRAPH = CityGraph(load_v2_map())
    _WORKER_TMP = Path(tmp_root)


def _worker_run(args: tuple[ScenarioSpec, float | None]) -> dict:
    spec, max_sim_s = args
    assert _WORKER_GRAPH is not None and _WORKER_TMP is not None
    return run_scenario(spec, _WORKER_GRAPH, _WORKER_TMP, max_sim_s=max_sim_s)


def run_suite(n_runs: int = 220, seed_offset: int = 0, max_sim_s: float | None = None,
              out_path: Path | None = DEFAULT_OUT, workers: int | None = None) -> dict:
    data = load_v2_map()
    graph = CityGraph(data)
    specs = generate_scenarios(graph, n_runs=n_runs, seed_offset=seed_offset)
    t0 = time.perf_counter()
    if workers is None:
        workers = min(6, os.cpu_count() or 1)
    results: list[dict] = []
    with tempfile.TemporaryDirectory() as td:
        if workers > 1 and n_runs >= 10:
            with ProcessPoolExecutor(max_workers=workers, initializer=_init_worker, initargs=(td,)) as pool:
                for idx, res in enumerate(pool.map(_worker_run, [(sp, max_sim_s) for sp in specs]), 1):
                    results.append(res)
                    if idx % 25 == 0 or idx == n_runs:
                        print(f"[suite] completed {idx}/{n_runs} ({round(time.perf_counter() - t0, 1)}s)", flush=True)
        else:
            tmp = Path(td)
            for idx, spec in enumerate(specs, 1):
                results.append(run_scenario(spec, graph, tmp, max_sim_s=max_sim_s))
                if idx % 25 == 0 or idx == n_runs:
                    print(f"[suite] completed {idx}/{n_runs} ({round(time.perf_counter() - t0, 1)}s)", flush=True)
    elapsed = round(time.perf_counter() - t0, 2)
    agg = aggregate_results(results, graph)
    report = {
        "disclaimer": "Virtual simulation evaluation only.",
        "seed_offset": seed_offset,
        "elapsed_s": elapsed,
        **agg,
        "scenarios": results,
    }
    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report, indent=2))
    return report


def format_baseline_table(report: dict) -> str:
    m = report["metrics"]
    c = report["coverage"]
    lines = [
        f"Phase Suite Results ({report['runs']} runs, {report['elapsed_s']}s, {m['total_distance_km']} km simulated)",
        f"Coverage: segments={c['segments_covered']}/{c['segments_total']}, "
        f"junction_types={c['junction_types_covered']}, directions={c['directions_covered']}",
        "",
        "| Metric | Measured | Target |",
        "|---|---|---|",
        f"| Collisions caused by ego (total) | {m['collisions_caused_by_ego']} ({m['collisions_total']}) | 0 |",
        f"| Missed AEB episodes (ticks) | {m['missed_aeb_episodes']} ({m['missed_aeb_ticks']}) [moving_fwd={m.get('missed_aeb_moving_forward', 0)}, stopped_hit={m.get('missed_aeb_stopped_rear_or_side', 0)}] | 0 |",
        f"| False AEB episodes (ticks) | {m['false_aeb_episodes']} ({m['false_aeb_ticks']}) | 0 |",
        f"| Route completion | {m['route_completion_pct']}% (avg prog {m['mean_route_progress_pct']}%) | >= 99% |",
        f"| Stuck > 30 s without valid reason | {m['stuck_over_30s_count']} | 0 |",
        f"| Jerk <= 2.5 m/s^3 (all non-AEB / moving) | {m['pct_ticks_jerk_le_2_5']}% / {m.get('moving_pct_ticks_jerk_le_2_5', 0)}% (moving max {m.get('moving_max_non_aeb_jerk_mps3', 0)} m/s^3) | >= 95% |",
        f"| Mean / p95 lateral error (all / moving) | {m['mean_lateral_error_m']} ({m.get('moving_mean_lateral_error_m', 0)}) m / {m['p95_lateral_error_m']} ({m.get('moving_p95_lateral_error_m', 0)}) m | <= 0.25 m |",
        f"| Steering reversals (total / per km) | {m['steering_reversals_total']} ({m['steering_reversals_per_km']}/km) | track |",
        f"| Headless control-loop p95 latency | {m['control_loop_latency_p95_ms']} ms (YOLO excl.) | <= 150 ms (GPU) |",
    ]
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description="Run closed-loop AV simulation evaluation suite.")
    ap.add_argument("--runs", type=int, default=220)
    ap.add_argument("--seed-offset", type=int, default=0)
    ap.add_argument("--max-sim-s", type=float, default=None)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()
    rep = run_suite(n_runs=args.runs, seed_offset=args.seed_offset,
                    max_sim_s=args.max_sim_s, out_path=args.out, workers=args.workers)
    print(format_baseline_table(rep))
    if rep["coverage"]["missing_segments"]:
        print("Missing segments:", rep["coverage"]["missing_segments"])


if __name__ == "__main__":
    main()
