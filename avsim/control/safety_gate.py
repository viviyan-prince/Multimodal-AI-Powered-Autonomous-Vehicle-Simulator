"""Predictive pedestrian safety, safe stopping-position planning, and 360-degree surround gate.

Uses ONLY perceived scene objects, raw LiDAR returns, and the planned ego path/map geometry.
Never imports or reads simulator ground truth.
Virtual simulation module only — not validated for real vehicles.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from avsim.fusion.lidar import lidar_points
from avsim.fusion.path import point_to_path

ZONES = (
    "FRONT",
    "FRONT_LEFT",
    "FRONT_RIGHT",
    "LEFT",
    "RIGHT",
    "REAR_LEFT",
    "REAR_RIGHT",
    "REAR",
)

# Default half-dimensions of the ego vehicle (matches web/src/three/dynamics.ts: 4.24 x 1.78 m)
EGO_HALF_LEN_M = 2.12
EGO_HALF_WID_M = 0.89


@dataclass
class TrackState:
    """Temporal state kept per tracked pedestrian/VRU across frames."""

    obj_id: str
    pos: np.ndarray
    vel: np.ndarray = field(default_factory=lambda: np.zeros(2))
    acc: np.ndarray = field(default_factory=lambda: np.zeros(2))
    first_t: float = 0.0
    last_t: float = 0.0
    hits: int = 1
    confidence: float = 0.5
    occluded_frames: int = 0


@dataclass
class PedestrianPrediction:
    """Uncertainty-aware trajectory prediction and corridor conflict assessment."""

    obj_id: str
    pos: tuple[float, float]
    vel: tuple[float, float]
    acc: tuple[float, float]
    speed_mps: float
    heading_rad: float
    distance_m: float
    motion_class: str
    confidence: float
    track_age_s: float
    fresh: bool
    occluded: bool
    predicted_path: list[tuple[float, float, float]]  # (x, y, uncertainty_radius_m)
    t_enter_s: float | None
    t_leave_s: float | None
    t_intersect_s: float | None
    conflict_s: float | None
    ttc_s: float | None
    in_corridor_conflict: bool


@dataclass
class SafeStopPlan:
    """Selected safe stopping position along the planned path relative to active crossings."""

    stop_s: float | None
    safe: bool
    reason: str
    standoff_m: float
    crossings_considered: int


@dataclass
class ZoneStatus:
    zone: str
    status: str                  # CLEAR | OCCUPIED | APPROACH | OCCLUDED | STALE
    min_range_m: float | None
    closing_mps: float | None
    ttc_s: float | None
    objects: list[str] = field(default_factory=list)
    predicted_occupied_s: float | None = None
    min_clearance_m: float | None = None


@dataclass
class GateDecision:
    verdict: str                 # ALLOW | WAIT | ABORT
    maneuver: str
    reason: str
    blocking_zones: list[str] = field(default_factory=list)


def _zone_of_point(x: float, y: float, half_len: float = EGO_HALF_LEN_M, half_wid: float = EGO_HALF_WID_M) -> str:
    """Assign an ego-frame point (x forward, y left) to one of the 8 surround zones."""
    if x > half_len:
        if y > half_wid:
            return "FRONT_LEFT"
        if y < -half_wid:
            return "FRONT_RIGHT"
        return "FRONT"
    if x < -half_len:
        if y > half_wid:
            return "REAR_LEFT"
        if y < -half_wid:
            return "REAR_RIGHT"
        return "REAR"
    return "LEFT" if y >= 0.0 else "RIGHT"


def _valid_lidar(cloud) -> bool:
    if cloud is None:
        return False
    arr = np.asarray(cloud, dtype=float)
    return arr.ndim == 1 and arr.size > 0 and bool(np.isfinite(arr).all() and arr.min() >= 0.0 and arr.max() <= 1.001)


class PedestrianPredictor:
    """Tracks VRU/pedestrians over time and predicts occupancy corridors with growing uncertainty."""

    def __init__(
        self,
        ego_half_len: float = EGO_HALF_LEN_M,
        ego_half_wid: float = EGO_HALF_WID_M,
        corridor_margin: float = 0.45,
        horizon_s: float = 3.5,
        dt_pred: float = 0.25,
        base_uncertainty_m: float = 0.45,
        uncertainty_growth_mps: float = 0.35,
        occlusion_keep_s: float = 0.6,
        stale_after_s: float = 0.5,
    ):
        self.ego_half_len = ego_half_len
        self.ego_half_wid = ego_half_wid
        self.corridor_margin = corridor_margin
        self.horizon_s = horizon_s
        self.dt_pred = dt_pred
        self.base_uncertainty_m = base_uncertainty_m
        self.uncertainty_growth_mps = uncertainty_growth_mps
        self.occlusion_keep_s = occlusion_keep_s
        self.stale_after_s = stale_after_s
        self.tracks: dict[str, TrackState] = {}

    def reset(self) -> None:
        self.tracks.clear()

    def _classify_motion(
        self, x: float, y: float, rvx: float, rvy: float, s_val: float, lat: float, toward: float, speed: float,
        occluded: bool, prev_lat: float | None,
    ) -> str:
        if occluded:
            return "occluded"
        if speed < 0.35:
            return "stationary_near_road" if abs(lat) < 6.0 else "stationary"
        if abs(toward) >= 0.45:
            if abs(lat) <= self.ego_half_wid + 0.7 and prev_lat is not None and abs(prev_lat) > self.ego_half_wid + 0.7:
                return "sudden_entry"
            if lat > 0 and toward > 0:
                return "crossing_L_to_R" if abs(lat) < 4.5 else "roadside_approach"
            if lat < 0 and toward > 0:
                return "crossing_R_to_L" if abs(lat) < 4.5 else "roadside_approach"
        if x < -self.ego_half_len and rvx > 0.3:
            return "approaching_rear"
        if x > self.ego_half_len and rvx < -0.3:
            return "approaching_front"
        return "parallel"

    def update(
        self,
        objects: list[dict] | None,
        ego_pos,
        ego_heading: float,
        ego_speed_mps: float,
        path_ego: np.ndarray,
        t: float,
        sensor_latency_s: float = 0.05,
    ) -> list[PedestrianPrediction]:
        co, si = math.cos(ego_heading), math.sin(ego_heading)
        # ego_to_world / world_to_ego rotation
        rot_e2w = np.array([[co, si], [-si, co]])
        ego_xy = np.asarray(ego_pos, dtype=float)
        ego_vel_w = ego_speed_mps * np.array([co, si])
        seen: set[str] = set()
        preds: list[PedestrianPrediction] = []
        path = np.asarray(path_ego, dtype=float) if path_ego is not None and len(path_ego) >= 2 else np.array([[0.0, 0.0], [30.0, 0.0]])

        prev_lats: dict[str, float] = {}
        for oid, tr in self.tracks.items():
            old_ego = (tr.pos - ego_xy) @ rot_e2w.T
            _, old_lat = point_to_path(path, old_ego)
            prev_lats[oid] = old_lat

        for o in (objects or []):
            if not self._is_pedestrian_candidate(o):
                continue
            if o.get("x") is None or o.get("y") is None:
                continue
            oid = str(o.get("id", ""))
            if not oid:
                continue
            seen.add(oid)
            ego_p = np.array([float(o["x"]), float(o["y"])])
            world_p = ego_p @ rot_e2w + ego_xy
            conf = float(o.get("confidence") if o.get("confidence") is not None else 0.5)
            tr = self.tracks.get(oid)
            if tr is None or t < tr.last_t:
                self.tracks[oid] = tr = TrackState(obj_id=oid, pos=world_p, first_t=t, last_t=t, hits=1, confidence=conf)
                # Seed velocity from SceneFusion if already converged
                if o.get("rel_vx") is not None and o.get("rel_vy") is not None:
                    rel_w = np.array([float(o["rel_vx"]), float(o["rel_vy"])]) @ rot_e2w
                    tr.vel = rel_w + ego_vel_w
            else:
                dt = max(t - tr.last_t, 1e-3)
                pred_p = tr.pos + tr.vel * dt
                resid = world_p - pred_p
                tr.pos = pred_p + 0.5 * resid
                new_vel = tr.vel + (0.2 / dt) * resid
                # Clamp realistic pedestrian/VRU speed (<= 8 m/s)
                sp = float(np.hypot(*new_vel))
                if sp > 8.0:
                    new_vel = new_vel * (8.0 / sp)
                if tr.hits >= 4:
                    raw_acc = (new_vel - tr.vel) / dt
                    tr.acc = 0.7 * tr.acc + 0.3 * np.clip(raw_acc, -4.0, 4.0)
                tr.vel = new_vel
                tr.last_t = t
                tr.hits += 1
                tr.confidence = 0.6 * tr.confidence + 0.4 * conf
                tr.occluded_frames = 0

            preds.append(self._predict_one(tr, ego_xy, rot_e2w, ego_vel_w, ego_speed_mps, path, t,
                                           sensor_latency_s, False, prev_lats.get(oid)))

        # Propagate temporarily occluded pedestrians instead of forgetting them on 1 missed frame
        for oid in list(self.tracks):
            if oid in seen:
                continue
            tr = self.tracks[oid]
            age_miss = t - tr.last_t
            if age_miss > self.occlusion_keep_s or t < tr.last_t:
                del self.tracks[oid]
                continue
            tr.occluded_frames += 1
            preds.append(self._predict_one(tr, ego_xy, rot_e2w, ego_vel_w, ego_speed_mps, path, t,
                                           sensor_latency_s, True, prev_lats.get(oid)))
        return preds

    @staticmethod
    def _is_pedestrian_candidate(o: dict) -> bool:
        if o.get("unconfirmed"):
            return False
        if o.get("category") == "VRU":
            sp = o.get("speed_mps")
            return o.get("class") in ("pedestrian", "person") or (o.get("class") != "motorcycle" and (sp is None or sp < 4.5))
        if o.get("category") not in ("UNCLASSIFIED", "TRAFFIC_CONTROL"):
            return False
        ext = o.get("extent_m")
        if ext is not None and ext > 1.25:
            return False
        sp = o.get("speed_mps")
        return sp is not None and 0.35 <= sp <= 3.5

    def _predict_one(
        self,
        tr: TrackState,
        ego_xy: np.ndarray,
        rot_e2w: np.ndarray,
        ego_vel_w: np.ndarray,
        ego_speed: float,
        path: np.ndarray,
        t: float,
        sensor_latency_s: float,
        occluded: bool,
        prev_lat: float | None,
    ) -> PedestrianPrediction:
        age_miss = max(0.0, t - tr.last_t)
        fresh = (not occluded) and age_miss <= self.stale_after_s
        # Constant-velocity + damped acceleration propagation from last measurement
        w_pos = tr.pos + tr.vel * age_miss
        ego_p = (w_pos - ego_xy) @ rot_e2w.T
        ego_v = tr.vel @ rot_e2w.T
        rel_v = (tr.vel - ego_vel_w) @ rot_e2w.T
        x, y = float(ego_p[0]), float(ego_p[1])
        rng = math.hypot(x, y)
        spd = float(np.hypot(*tr.vel))
        hdg = math.atan2(float(ego_v[1]), float(ego_v[0])) if spd > 0.2 else 0.0
        s0, lat0 = point_to_path(path, ego_p)
        # Future lateral projection to determine whether moving toward corridor
        _, lat_f = point_to_path(path, ego_p + ego_v * 0.5)
        toward = (lat0 - lat_f) * math.copysign(2.0, lat0) if abs(lat0) > 1e-4 else 0.0
        mcls = self._classify_motion(x, y, float(rel_v[0]), float(rel_v[1]), s0, lat0, toward, spd, occluded, prev_lat)

        n_steps = max(1, int(round(self.horizon_s / self.dt_pred)))
        taus = np.arange(n_steps + 1, dtype=float) * self.dt_pred
        uncs = self.base_uncertainty_m + self.uncertainty_growth_mps * (taus + age_miss)
        p_future_w = w_pos[None, :] + tr.vel[None, :] * taus[:, None] + 0.25 * tr.acc[None, :] * (taus[:, None] ** 2)
        p_future_e = (p_future_w - ego_xy[None, :]) @ rot_e2w.T
        pred_path: list[tuple[float, float, float]] = [
            (round(float(p_future_e[k, 0]), 2), round(float(p_future_e[k, 1]), 2), round(float(uncs[k]), 2))
            for k in range(n_steps + 1)
        ]
        # Vectorised point-to-path across all prediction steps
        seg = np.diff(path, axis=0)
        seg_l = np.hypot(seg[:, 0], seg[:, 1])
        keep = seg_l >= 1e-6
        t_enter = t_leave = t_intersect = conflict_s = None
        half_corridor = self.ego_half_wid + self.corridor_margin
        if keep.any():
            sa, sl = path[:-1][keep], seg_l[keep]
            u = seg[keep] / sl[:, None]
            s_acc = np.concatenate([[0.0], np.cumsum(sl[:-1])])
            lo = np.zeros(len(sl)); lo[0] = -np.inf
            hi = sl.copy(); hi[-1] = np.inf
            dlt = p_future_e[:, None, :] - sa[None, :, :]
            tp = np.clip((dlt * u[None, :, :]).sum(axis=2), lo[None, :], hi[None, :])
            rel = dlt - u[None, :, :] * tp[..., None]
            dists = np.hypot(rel[..., 0], rel[..., 1])
            bi = np.argmin(dists, axis=1)
            kk = np.arange(n_steps + 1)
            s_ks = s_acc[bi] + tp[kk, bi]
            lat_ks = dists[kk, bi]
            inside = (s_ks >= -self.ego_half_len) & (lat_ks <= half_corridor + uncs)
            hits_idx = np.nonzero(inside)[0]
            if len(hits_idx):
                first = int(hits_idx[0])
                t_enter = float(taus[first])
                conflict_s = float(s_ks[first])
                t_leave = float(taus[int(hits_idx[-1])])
                ego_s = np.maximum(0.0, ego_speed * np.maximum(0.0, taus[hits_idx] - sensor_latency_s))
                ego_f = ego_s + self.ego_half_len
                ego_r = ego_s - self.ego_half_len
                inter = (ego_r <= s_ks[hits_idx] + uncs[hits_idx]) & (s_ks[hits_idx] - uncs[hits_idx] <= ego_f + 0.5)
                if inter.any():
                    t_intersect = float(taus[hits_idx[int(np.nonzero(inter)[0][0])]])

        closing = -(x * float(rel_v[0]) + y * float(rel_v[1])) / max(rng, 1e-3)
        ttc = round(rng / closing, 2) if closing > 0.3 else None
        conflict = (t_enter is not None) and (t_enter <= self.horizon_s) and (
            conflict_s is not None and conflict_s > -self.ego_half_len
        )
        return PedestrianPrediction(
            obj_id=tr.obj_id,
            pos=(round(x, 2), round(y, 2)),
            vel=(round(float(ego_v[0]), 2), round(float(ego_v[1]), 2)),
            acc=(round(float(tr.acc[0]), 2), round(float(tr.acc[1]), 2)),
            speed_mps=round(spd, 2),
            heading_rad=round(hdg, 3),
            distance_m=round(rng, 2),
            motion_class=mcls,
            confidence=round(tr.confidence, 2),
            track_age_s=round(max(0.0, t - tr.first_t), 2),
            fresh=fresh,
            occluded=occluded,
            predicted_path=pred_path,
            t_enter_s=round(t_enter, 2) if t_enter is not None else None,
            t_leave_s=round(t_leave, 2) if t_leave is not None else None,
            t_intersect_s=round(t_intersect, 2) if t_intersect is not None else None,
            conflict_s=round(conflict_s, 2) if conflict_s is not None else None,
            ttc_s=ttc,
            in_corridor_conflict=conflict,
        )


def plan_safe_stop(
    ego_speed_mps: float,
    crossing_lines_s: list[float],
    ego_half_len: float = EGO_HALF_LEN_M,
    standoff_m: float = 2.0,
    comfort_decel_mps2: float = 3.0,
    max_decel_mps2: float = 8.5,
    latency_s: float = 0.15,
    drivable_end_s: float = 200.0,
) -> SafeStopPlan:
    """Choose a reachable safe stopping position before active pedestrian crossings.

    Never selects a stop line inside `[s_cross - standoff_m, s_cross + ego_half_len]`.
    If stopping ahead of the nearest crossing is physically unreachable even at
    `max_decel_mps2`, returns a controlled minimum-risk stop flag so the controller
    decelerates safely while reporting the limitation honestly.
    """
    active = sorted(s for s in crossing_lines_s if s > 0.0 and s <= drivable_end_s)
    if not active:
        return SafeStopPlan(stop_s=None, safe=True, reason="no_crossing", standoff_m=standoff_m, crossings_considered=0)

    d_comfort = ego_speed_mps * latency_s + ego_speed_mps * ego_speed_mps / (2.0 * max(comfort_decel_mps2, 0.5))
    d_max = ego_speed_mps * latency_s + ego_speed_mps * ego_speed_mps / (2.0 * max(max_decel_mps2, 1.0))

    nearest_cross = active[0]
    target_stop = nearest_cross - ego_half_len - standoff_m
    if target_stop >= d_comfort:
        return SafeStopPlan(
            stop_s=round(target_stop, 2),
            safe=True,
            reason="standoff_before_crossing",
            standoff_m=standoff_m,
            crossings_considered=len(active),
        )
    if target_stop >= d_max:
        return SafeStopPlan(
            stop_s=round(target_stop, 2),
            safe=True,
            reason="hard_stop_before_crossing",
            standoff_m=standoff_m,
            crossings_considered=len(active),
        )
    # Unreachable standoff: controlled minimum-risk stop at earliest safe bumper position.
    return SafeStopPlan(
        stop_s=round(max(0.0, target_stop), 2),
        safe=False,
        reason="mrm_no_safe_stop",
        standoff_m=standoff_m,
        crossings_considered=len(active),
    )


def predictive_stop_constraint(predictions: list[PedestrianPrediction], speed: float,
                               stop_at: float | None, stop_margin: float, latency: float) -> tuple[float, str] | None:
    """Combine stable pedestrian predictions with the reachable stopping envelope.

    A future corridor intersection alone is insufficient: it must overlap the
    driving time or the intended stationary vehicle footprint. This prevents
    slowing for distant walkers whose paths do not cross at the same time.
    """
    crossing_lines = []
    for pred in predictions:
        s = pred.conflict_s
        if (not pred.in_corridor_conflict or s is None or s <= EGO_HALF_LEN_M
                or pred.track_age_s < .35 or pred.confidence < .65
                or pred.speed_mps < .45 or pred.speed_mps > 2.8
                or pred.t_enter_s is None or pred.t_enter_s > 2.5):
            continue
        if pred.motion_class not in ("crossing_L_to_R", "crossing_R_to_L", "roadside_approach", "sudden_entry", "occluded"):
            continue
        # A planned stop must leave the entire car clear of the walking line.
        queue_overlap = stop_at is not None and abs(s - stop_at) <= EGO_HALF_LEN_M + 1.5
        drive_overlap = pred.t_intersect_s is not None and pred.t_intersect_s <= 2.5
        if queue_overlap or drive_overlap:
            crossing_lines.append(s)
    plan = plan_safe_stop(max(0., speed), crossing_lines, latency_s=latency)
    if plan.stop_s is None:
        return None
    # DecisionEngine subtracts stop_margin from the distance supplied here.
    return (plan.stop_s + stop_margin, "yield_predicted_crossing")


class SurroundSafetyGate:
    """360-degree 8-zone occupancy model governing manoeuvres independently of front AEB."""

    def __init__(
        self,
        ego_half_len: float = EGO_HALF_LEN_M,
        ego_half_wid: float = EGO_HALF_WID_M,
        lidar_range_m: float = 50.0,
        side_clearance_m: float = 1.6,
        front_clearance_m: float = 4.0,
        rear_clearance_m: float = 3.5,
    ):
        self.ego_half_len = ego_half_len
        self.ego_half_wid = ego_half_wid
        self.lidar_range_m = lidar_range_m
        self.side_clearance_m = side_clearance_m
        self.front_clearance_m = front_clearance_m
        self.rear_clearance_m = rear_clearance_m
        self.zones: dict[str, ZoneStatus] = {
            z: ZoneStatus(zone=z, status="STALE", min_range_m=None, closing_mps=None, ttc_s=None) for z in ZONES
        }

    def update(
        self,
        lidar_cloud,
        scene_objects: list[dict] | None,
        ped_preds: list[PedestrianPrediction] | None = None,
        lidar_stale: bool = False,
        perception_stale: bool = False,
    ) -> dict[str, ZoneStatus]:
        if lidar_stale or not _valid_lidar(lidar_cloud):
            # Fail safe: unseen/invalid sensors are STALE, never CLEAR.
            self.zones = {
                z: ZoneStatus(zone=z, status="STALE", min_range_m=None, closing_mps=None, ttc_s=None) for z in ZONES
            }
            return self.zones

        zones: dict[str, ZoneStatus] = {
            z: ZoneStatus(zone=z, status="CLEAR", min_range_m=None, closing_mps=None, ttc_s=None) for z in ZONES
        }

        # 1. Raw 360-degree LiDAR returns (vectorised; works even when YOLO is stale/down)
        _, ranges, pts = lidar_points(lidar_cloud, self.lidar_range_m)
        if len(pts):
            px, py = pts[:, 0], pts[:, 1]
            hl, hw = self.ego_half_len, self.ego_half_wid
            front = px > hl
            rear = px < -hl
            left = py > hw
            right = py < -hw
            dx = np.maximum(0.0, np.abs(px) - hl)
            dy = np.maximum(0.0, np.abs(py) - hw)
            zone_masks = (
                ("FRONT", front & ~left & ~right, dx, self.front_clearance_m),
                ("FRONT_LEFT", front & left, np.hypot(dx, dy), self.front_clearance_m),
                ("FRONT_RIGHT", front & right, np.hypot(dx, dy), self.front_clearance_m),
                ("REAR", rear & ~left & ~right, dx, self.rear_clearance_m),
                ("REAR_LEFT", rear & left, np.hypot(dx, dy), self.rear_clearance_m),
                ("REAR_RIGHT", rear & right, np.hypot(dx, dy), self.rear_clearance_m),
                ("LEFT", ~front & ~rear & (py >= 0.0), dy, self.side_clearance_m),
                ("RIGHT", ~front & ~rear & (py < 0.0), dy, self.side_clearance_m),
            )
            for zn, mask, edge_d, thresh in zone_masks:
                if mask.any():
                    zs = zones[zn]
                    zs.min_range_m = round(float(ranges[mask].min()), 2)
                    zs.min_clearance_m = round(float(edge_d[mask].min()), 3)
                    if zs.min_clearance_m <= thresh:
                        zs.status = "OCCUPIED"

        # 2. Fused/tracked objects add closing speed, TTC, and predicted 1-3 s occupancy
        for o in (scene_objects or []):
            if o.get("x") is None or o.get("y") is None:
                continue
            zn = _zone_of_point(float(o["x"]), float(o["y"]), self.ego_half_len, self.ego_half_wid)
            zs = zones[zn]
            zs.objects.append(str(o.get("id", "")))
            rng = o.get("range_m")
            if rng is not None and (zs.min_range_m is None or float(rng) < zs.min_range_m):
                zs.min_range_m = round(float(rng), 2)
            cl = o.get("closing_mps")
            if cl is not None and (zs.closing_mps is None or float(cl) > zs.closing_mps):
                zs.closing_mps = round(float(cl), 2)
            ttc = o.get("ttc_s")
            if ttc is not None and (zs.ttc_s is None or float(ttc) < zs.ttc_s):
                zs.ttc_s = round(float(ttc), 2)
            if zs.status == "CLEAR" and ttc is not None and float(ttc) < 3.0:
                zs.status = "APPROACH"
                zs.predicted_occupied_s = round(float(ttc), 2)

        # 3. Predictive pedestrian occupancy (independent of front detector)
        for pp in (ped_preds or []):
            for tau_idx, (px, py, unc) in enumerate(pp.predicted_path):
                zn = _zone_of_point(px, py, self.ego_half_len + unc * 0.5, self.ego_half_wid + unc * 0.5)
                zs = zones[zn]
                if pp.obj_id not in zs.objects:
                    zs.objects.append(pp.obj_id)
                if zs.status == "CLEAR" and (pp.in_corridor_conflict or tau_idx * 0.25 <= 2.0 and pp.speed_mps >= 0.4):
                    zs.status = "APPROACH" if tau_idx > 0 else "OCCUPIED"
                    zs.predicted_occupied_s = round(tau_idx * 0.25, 2)

        # 4. If camera perception is stale, forward non-occupied zones note degraded confidence
        #    (LiDAR still marks real OCCUPIED obstacles; never hides side/rear hazards).
        if perception_stale:
            for zn in ("FRONT", "FRONT_LEFT", "FRONT_RIGHT"):
                if zones[zn].status == "CLEAR":
                    zones[zn].status = "OCCLUDED"

        self.zones = zones
        return zones

    def _edge_clearance(self, px: float, py: float, zone: str) -> float:
        if zone == "FRONT":
            return max(0.0, px - self.ego_half_len)
        if zone == "REAR":
            return max(0.0, -px - self.ego_half_len)
        if zone in ("LEFT", "RIGHT"):
            return max(0.0, abs(py) - self.ego_half_wid)
        dx = max(0.0, abs(px) - self.ego_half_len)
        dy = max(0.0, abs(py) - self.ego_half_wid)
        return math.hypot(dx, dy)

    def check_route_maneuver(self, maneuver: str, ego_speed_mps: float = 0.0) -> GateDecision:
        """Immediate body-clearance gate layered on top of mapped right-of-way
        and existing dynamic target-lane gap checks. Broad diagnostic zones
        can include traffic going the other way and must not veto an entire
        junction simply because a distant object is present.
        """
        base = self.check_maneuver(maneuver, ego_speed_mps)
        if base.reason == "sensor_stale_or_invalid":
            return base
        side = "LEFT" if maneuver.endswith("left") else "RIGHT"
        required = (side, "FRONT_" + side, "REAR_" + side) if maneuver.startswith("lane_change") else (side, "FRONT_" + side)
        clearance = 1.25 if maneuver.startswith("turn") else 1.6
        close = [z for z in required if self.zones[z].min_clearance_m is not None
                 and self.zones[z].min_clearance_m <= clearance]
        if close:
            return GateDecision("ABORT" if maneuver.startswith("lane_change") else "WAIT",
                                maneuver, "immediate_body_clearance", close)
        return GateDecision("ALLOW", maneuver, "route_clear", [])

    def check_maneuver(self, maneuver: str, ego_speed_mps: float = 0.0) -> GateDecision:
        req = {
            "start": ("FRONT", "FRONT_LEFT", "FRONT_RIGHT"),
            "cruise": ("FRONT",),
            "lane_change_left": ("LEFT", "FRONT_LEFT", "REAR_LEFT"),
            "lane_change_right": ("RIGHT", "FRONT_RIGHT", "REAR_RIGHT"),
            "turn_left": ("FRONT", "FRONT_LEFT", "LEFT"),
            "turn_right": ("FRONT", "FRONT_RIGHT", "RIGHT"),
            "reverse": ("REAR", "REAR_LEFT", "REAR_RIGHT"),
            "pull_over": ("RIGHT", "FRONT_RIGHT", "REAR_RIGHT"),
            "stationary_hold": ("FRONT", "FRONT_LEFT", "FRONT_RIGHT", "LEFT", "RIGHT", "REAR"),
        }.get(maneuver, ("FRONT",))

        stale = [z for z in req if self.zones[z].status == "STALE"]
        if stale:
            return GateDecision(verdict="ABORT" if ego_speed_mps > 0.5 else "WAIT", maneuver=maneuver,
                                reason="sensor_stale_or_invalid", blocking_zones=stale)
        occ = [z for z in req if self.zones[z].status == "OCCUPIED"]
        if occ:
            return GateDecision(verdict="ABORT" if maneuver in ("lane_change_left", "lane_change_right", "reverse") else "WAIT",
                                maneuver=maneuver, reason="zone_occupied", blocking_zones=occ)
        app = [z for z in req if self.zones[z].status in ("APPROACH", "OCCLUDED")]
        if app:
            return GateDecision(verdict="WAIT", maneuver=maneuver, reason="zone_approach_or_occluded", blocking_zones=app)
        return GateDecision(verdict="ALLOW", maneuver=maneuver, reason="clear", blocking_zones=[])
