"""Camera-LiDAR fusion and scene understanding (no simulator ground truth).

Inputs per tick: YOLO + ByteTrack detections, LiDAR beam ranges, the camera model,
simulator lane geometry (HD-map assumption) and ego state.

1. Each camera detection gets a monocular range from its box bottom (ground plane).
2. LiDAR hits are clustered. A cluster whose bearing falls inside a box's bearing
   interval and agrees with the monocular range (gate) is fused: LiDAR range +
   camera class. Otherwise the detection keeps its monocular estimate.
3. Clusters not claimed by any detection become UNCLASSIFIED LiDAR obstacles
   (an independent channel: catches missed vehicles, cones, barriers).
4. Objects are tracked in the world frame (relative speed, TTC) and assigned a zone:
   IN_PATH (inside the predicted-path corridor) > EGO_LANE > ADJACENT_LEFT/RIGHT > OTHER.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from avsim.fusion.camera_model import CameraModel
from avsim.fusion.lidar import cluster_points, lidar_points
from avsim.fusion.path import point_to_path, points_lateral
from avsim.fusion.tracking import TrackBank
from avsim.perception.class_map import TRAFFIC_CONTROL, UNCLASSIFIED, VEHICLE, VRU
from avsim.sim.lanes import LaneGeometry, ego_to_world

IN_PATH, EGO_LANE, ADJ_L, ADJ_R, OTHER = "IN_PATH", "EGO_LANE", "ADJACENT_LEFT", "ADJACENT_RIGHT", "OTHER"
HALF_WIDTH = {VEHICLE: 0.9, VRU: 0.4, UNCLASSIFIED: 0.5, TRAFFIC_CONTROL: 0.3}


@dataclass
class FusionConfig:
    ego_half_width: float = 0.95
    corridor_margin: float = 0.3
    gate_abs_m: float = 3.0
    gate_rel: float = 0.3
    bbox_shrink: float = 0.1        # ignore box edges when collecting LiDAR bearings
    lidar_range_m: float = 50.0
    ttc_min_closing_mps: float = 0.3
    cut_in_lat_speed_mps: float = 0.5
    cut_in_min_speed_mps: float = 2.0     # parked objects cannot cut in
    cut_in_min_hits: int = 8              # velocity must have converged
    cut_in_confirm_frames: int = 1        # consecutive measured predictions required
    cut_in_horizon_s: float = 1.0
    min_track_hits_for_velocity: int = 5
    max_extra_closing_mps: float = 3.0   # in-path objects ahead cannot close faster than ego speed + this
    # Optional: a LiDAR-measured object is IN_PATH only if a measured point of it lies inside the strip the car
    # sweeps (ego_half_width + corridor_margin). The points are the vehicle's surface, so adding HALF_WIDTH to them
    # counts its width twice and puts a bus that stays in the next lane into the path. Cut-ins are judged by the
    # motion of that edge too: the mean measured point moves sideways when the view changes from a vehicle's rear
    # to its side, although the vehicle keeps its lane. False = original rules.
    measured_edge: bool = False
    track_alpha: float = 0.5
    track_beta: float = 0.15
    semantic_hold_s: float = 0.0      # reuse camera class only on a continuously observed LiDAR track


def _extent(pts: np.ndarray) -> float:
    """Largest span of a LiDAR cluster (m): ~0.7 for a pedestrian, >= 1.5 for a car's visible side."""
    if len(pts) < 2:
        return 0.0
    d = pts[:, None, :] - pts[None, :, :]
    return round(float(np.sqrt((d ** 2).sum(-1)).max()), 2)


class SceneFusion:
    def __init__(self, cfg: FusionConfig | None = None):
        self.cfg = cfg or FusionConfig()
        self.tracks = TrackBank(alpha=self.cfg.track_alpha, beta=self.cfg.track_beta)
        self.edges: dict[str, tuple[float, float, float, int]] = {}    # key -> (t, edge, rate, hits)
        self.labels: dict[str, tuple[float, dict]] = {}
        self.cut_in_hits: dict[str, int] = {}

    def reset(self) -> None:
        self.tracks.reset()
        self.edges.clear()
        self.labels.clear()
        self.cut_in_hits.clear()

    # ------------------------------------------------------------------ main
    def update(self, detections: list[dict], lidar_cloud, cam: CameraModel, lane: LaneGeometry,
               ego_speed_mps: float, path_ego: np.ndarray, t: float) -> dict:
        c = self.cfg
        n_rays = len(lidar_cloud)
        idx, dist, pts = lidar_points(lidar_cloud, c.lidar_range_m)
        clusters = cluster_points(idx, dist, pts, n_rays)
        cam_bearings = [cam.bearing_from_camera(cl.pts) for cl in clusters]
        claimed: dict[int, float] = {}          # cluster index -> best |range error|
        assignment: dict[int, int] = {}         # detection index -> cluster index

        # ---- 1+2: camera detections, monocular range, LiDAR association ----
        mono: list = []
        for di, d in enumerate(detections):
            x1, y1, x2, y2 = d["bbox"]
            gp = cam.ground_point((x1 + x2) / 2, y2)
            mono.append(gp)
            w = x2 - x1
            b_left = float(cam.column_bearing(x1 + c.bbox_shrink * w))
            b_right = float(cam.column_bearing(x2 - c.bbox_shrink * w))
            mono_r = math.hypot(*gp) if gp else None
            best = None
            for ci, cl in enumerate(clusters):
                inside = (cam_bearings[ci] <= b_left) & (cam_bearings[ci] >= b_right)
                if not inside.any():
                    continue
                r = float(cl.ranges[inside].min())
                if mono_r is not None:
                    err = abs(r - mono_r)
                    if err > max(c.gate_abs_m, c.gate_rel * mono_r):
                        continue
                else:
                    err = 0.0                        # box above horizon: accept nearest in bearing
                if best is None or err < best[1]:
                    best = (ci, err)
            if best is not None:
                ci, err = best
                if ci not in claimed or err < claimed[ci]:
                    # a cluster belongs to the detection that agrees best
                    for dj, cj in list(assignment.items()):
                        if cj == ci:
                            del assignment[dj]
                    claimed[ci] = err
                    assignment[di] = ci

        objects = []
        heading = lane.heading
        ego_vel_world = ego_speed_mps * np.array([math.cos(heading), math.sin(heading)])
        used_keys: set = set()
        measured_keys = {}
        if c.semantic_hold_s > 0:
            # Associate the same LiDAR measurement whether or not YOLO finished
            # this frame. Camera-only detections still use their own tracks.
            self.tracks.prune(t)
            for ci, cl in enumerate(clusters):
                face = cl.pts[cl.ranges <= cl.near_range + 1.5]
                pos = np.array([cl.near_point[0], face[:, 1].mean()])
                world = ego_to_world(pos[None], lane.pos, heading)[0]
                key = self.tracks.match_lidar(world, t, used_keys, max_age_s=c.semantic_hold_s)
                measured_keys[ci] = (key, pos)
                used_keys.add(key)

        for di, d in enumerate(detections):
            if di in assignment:
                cl = clusters[assignment[di]]
                ci = assignment[di]
                inside = (cam_bearings[ci] <= float(cam.column_bearing(d["bbox"][0]))) & \
                         (cam_bearings[ci] >= float(cam.column_bearing(d["bbox"][2])))
                sel_pts = cl.pts[inside] if inside.any() else cl.pts
                sel_r = cl.ranges[inside] if inside.any() else cl.ranges
                near = sel_pts[np.argmin(sel_r)]
                face = sel_pts[sel_r <= sel_r.min() + 1.5]
                pos = np.array([near[0], face[:, 1].mean()])
                source = "fused"
            elif mono[di] is not None:
                pos = np.array(mono[di])
                source = "camera"
            else:
                pos = None
                source = "camera_no_range"
            key = f"C{d['track_id']}" if d.get("track_id") is not None else None
            if di in assignment and ci in measured_keys:
                key, pos = measured_keys[ci]
                self.labels[key] = (t, {**d, "bbox": None})
            o = self._make(d.get("category", UNCLASSIFIED), source, pos, key, d, lane,
                           ego_vel_world, path_ego, t, used_keys, surface=sel_pts if di in assignment else None)
            if di in assignment:
                o["extent_m"] = _extent(sel_pts)
            objects.append(o)

        # ---- 3: LiDAR-only obstacles ----
        for ci, cl in enumerate(clusters):
            if ci in claimed:
                continue
            near = cl.near_point
            face = cl.pts[cl.ranges <= cl.near_range + 1.5]
            pos = np.array([near[0], face[:, 1].mean()])
            if ci in measured_keys:
                key, pos = measured_keys[ci]
            else:
                world = ego_to_world(pos[None], lane.pos, heading)[0]
                key = self.tracks.match_lidar(world, t, used_keys)
            label_t, label = self.labels.get(key, (-math.inf, None))
            label = label if t - label_t <= c.semantic_hold_s else None
            category = label.get("category", UNCLASSIFIED) if label else UNCLASSIFIED
            o = self._make(category, "lidar", pos, key, label, lane, ego_vel_world, path_ego, t,
                           used_keys, n_points=len(cl.ranges), surface=cl.pts)
            o["extent_m"] = _extent(cl.pts)
            objects.append(o)

        self.tracks.prune(t)
        self.labels = {k: entry for k, entry in self.labels.items() if k in used_keys and t - entry[0] <= c.semantic_hold_s}
        self.cut_in_hits = {k: hits for k, hits in self.cut_in_hits.items() if k in used_keys}
        self.edges = {k: e for k, e in self.edges.items() if k in self.tracks.tracks and t - e[0] <= 1.0}
        ranked = [o for o in objects if o["zone"] == IN_PATH and o["x"] is not None and o["x"] > 0]
        lead = min(ranked, key=lambda o: o["path_s"]) if ranked else None
        return {
            "objects": objects,
            "lead_id": lead["id"] if lead else None,
            "lidar_points": [[round(float(x), 2), round(float(y), 2)] for x, y in pts],
            "n_lidar_clusters": len(clusters),
        }

    # ------------------------------------------------------------------ helpers
    def _make(self, category, source, pos, key, det, lane: LaneGeometry, ego_vel_world, path_ego, t,
              used_keys: set, n_points: int | None = None, surface: np.ndarray | None = None) -> dict:
        c = self.cfg
        obj = {
            "id": key or f"D{id(det) % 100000}", "source": source, "category": category,
            "class": det["class"] if det else None, "confidence": det["confidence"] if det else None,
            "track_id": det.get("track_id") if det else None, "bbox": det["bbox"] if det else None,
            "x": None, "y": None, "range_m": None, "bearing_deg": None,
            "rel_vx": None, "rel_vy": None, "closing_mps": None, "ttc_s": None,
            "lane": None, "zone": OTHER, "path_s": None, "path_lateral": None, "cut_in": False,
            "speed_mps": None, "extent_m": None,
        }
        if n_points is not None:
            obj["lidar_points"] = n_points
        if pos is None:
            return obj
        x, y = float(pos[0]), float(pos[1])
        rng = math.hypot(x, y)
        obj.update(x=round(x, 2), y=round(y, 2), range_m=round(rng, 2), bearing_deg=round(math.degrees(math.atan2(y, x)), 1))
        world = ego_to_world(np.array([[x, y]]), lane.pos, lane.heading)[0]

        hits = 0
        if key is not None:
            used_keys.add(key)
            track_source = "lidar" if c.semantic_hold_s > 0 and surface is not None else source
            tr = self.tracks.update(key, world, t, track_source)
            hits = tr.hits
            if tr.hits >= c.min_track_hits_for_velocity:
                obj["speed_mps"] = round(float(np.hypot(*tr.vel)), 2)
                rel_w = tr.vel - ego_vel_world
                ch, sh = math.cos(lane.heading), math.sin(lane.heading)
                rvx, rvy = rel_w[0] * ch + rel_w[1] * sh, -rel_w[0] * sh + rel_w[1] * ch
                closing = -(x * rvx + y * rvy) / max(rng, 1e-3)
                obj.update(rel_vx=round(rvx, 2), rel_vy=round(rvy, 2), closing_mps=round(closing, 2))
                if closing > c.ttc_min_closing_mps:
                    obj["ttc_s"] = round(rng / closing, 2)

        # ---- zone assignment ----
        lane_idx, _, _ = lane.lane_of_point(world)
        if lane_idx is not None:
            rel = lane_idx - lane.lane_index
            obj["lane"] = int(rel)
            obj["zone"] = EGO_LANE if rel == 0 else ADJ_L if rel == -1 else ADJ_R if rel == 1 else OTHER
        s, lat = point_to_path(path_ego, (x, y))
        obj["path_s"], obj["path_lateral"] = round(s, 2), round(lat, 2)
        corridor = c.ego_half_width + c.corridor_margin + HALF_WIDTH.get(category, 0.5)
        inside, edge = abs(lat) <= corridor, None
        if c.measured_edge and surface is not None:
            ahead = surface[surface[:, 0] > 0]
            if len(ahead):
                stations, e = points_lateral(path_ego, ahead, extend=False, return_station=True)
                valid = stations > 0.
                edge = float(np.abs(e[valid]).min()) if valid.any() else 1e3
                hits_path = valid & (np.abs(e) <= c.ego_half_width + c.corridor_margin)
                inside = bool(hits_path.any())
                if inside:
                    # Use the actual path-occupying surface, not the nearer
                    # corner of a vehicle that is mostly in the adjacent lane.
                    k = np.where(hits_path)[0][np.argmin(stations[hits_path])]
                    s = float(stations[k])
                    obj["path_s"] = round(s, 2)
                    obj["range_m"] = round(float(np.linalg.norm(ahead[k])), 2)
                    rng = obj["range_m"]
            else:
                edge, inside = 1e3, False
            if key is not None:
                toward_edge, edge_hits = self._edge_motion(key, edge, t)
        if s > 0 and inside and x > 0:
            obj["zone"] = IN_PATH
        if obj["zone"] == IN_PATH and obj["closing_mps"] is not None:
            ego_speed = float(np.hypot(*ego_vel_world))
            cap = ego_speed + c.max_extra_closing_mps
            if obj["closing_mps"] > cap:
                obj["closing_mps"] = round(cap, 2)
            obj["ttc_s"] = round(rng / obj["closing_mps"], 2) if obj["closing_mps"] > c.ttc_min_closing_mps else None
        # Keep measuring an adjacent vehicle's merge as its first corner
        # enters the corridor. The rest of its body can still be beside it.
        merging = obj["zone"] in (ADJ_L, ADJ_R) or (c.cut_in_confirm_frames > 1 and edge is not None
                                                   and obj["zone"] == IN_PATH and obj["lane"] in (-1, 1))
        if merging and obj["rel_vy"] is not None and key is not None \
                and hits >= c.cut_in_min_hits and (obj["speed_mps"] or 0) >= c.cut_in_min_speed_mps:
            if edge is not None:
                toward, start, limit = toward_edge, edge, c.ego_half_width + c.corridor_margin
                ok = edge_hits >= c.cut_in_min_hits
            else:
                toward = float(-np.sign(obj["path_lateral"]) * obj["rel_vy"])
                start, limit, ok = abs(obj["path_lateral"]), corridor + 0.5, True
            predicted = start - toward * c.cut_in_horizon_s
            obj["cut_in"] = bool(ok and toward > c.cut_in_lat_speed_mps and abs(obj["path_lateral"]) < 4.5
                                 and predicted < limit and x > 0)
        if key is not None and c.cut_in_confirm_frames > 1:
            # A change in visible face can move the measured edge for one scan.
            # Confirm a cut-in across measured scans before changing the ACC target.
            if obj["cut_in"] and surface is not None:
                hits = self.cut_in_hits.get(key, 0) + 1
                self.cut_in_hits[key] = hits
                obj["cut_in"] = hits >= c.cut_in_confirm_frames
            else:
                self.cut_in_hits.pop(key, None)
        return obj

    def _edge_motion(self, key: str, edge: float, t: float) -> tuple[float, int]:
        """Smoothed speed (m/s) of an object's nearest edge towards the path centre, and the samples behind it."""
        last = self.edges.get(key)
        if last is None or abs(edge - last[1]) > 1.0:                  # new object, or another part of the scene
            self.edges[key] = (t, edge, 0.0, 1)
            return 0.0, 1
        t0, e0, rate, hits = last
        dt = max(t - t0, 1e-3)
        r = edge - (e0 + rate * dt)
        self.edges[key] = (t, e0 + rate * dt + self.cfg.track_alpha * r, rate + self.cfg.track_beta / dt * r, hits + 1)
        return -self.edges[key][2], hits + 1
