"""Autopilot decision engine: camera detections + LiDAR + lane geometry -> steering/throttle/brake.

Built on the validated Colab baseline laws (avsim/control/baseline.py):
- Lateral: the same lookahead steering law on the simulator lane geometry.
- Longitudinal: the same time-headway target speed and throttle law, but the lead
  object comes from SCENE FUSION (lane/path-aware YOLO+LiDAR objects and LiDAR-only
  obstacles) instead of a raw +/-15 deg LiDAR cone that also catches adjacent lanes.
- Category-aware behaviour: vulnerable road users get a larger gap, a speed cap
  when near the path and earlier TTC braking stages.
- Braking: the Colab stopping-distance AEB rule stays primary (velocity-free, robust);
  TTC stages add forward-collision warning and partial braking.
- Independent LiDAR safety net: a narrow raw-LiDAR sector straight ahead can always
  trigger AEB, whatever perception and fusion concluded.
- Degraded mode when perception is stale: speed cap; minimal-risk stop if it stays stale.
Simulation parameters only, not validated for real vehicles.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

import numpy as np

from avsim.control.baseline import BaselineController, BaselineParams
from avsim.fusion.scene import IN_PATH
from avsim.perception.class_map import TRAFFIC_CONTROL, UNCLASSIFIED, VRU

CRUISE, FOLLOW, STOP_HOLD, AEB, DEGRADED, MRM = "CRUISE", "FOLLOW", "STOP_HOLD", "AEB", "DEGRADED", "MINIMAL_RISK_STOP"


@dataclass
class DecisionParams:
    set_speed_kmh: float = 40.0
    speed_limit_kmh: float = 150.0
    curve_mode: str = "lateral_accel"     # "lateral_accel" | "fixed" (Colab: 15 km/h on circular lanes)
    curve_speed_kmh: float = 15.0
    max_lat_accel: float = 2.0            # m/s^2 comfort limit for curve speed
    curve_preview_extra_m: float = 15.0
    min_gap_m: float = 8.0                # Colab
    time_headway_s: float = 1.5           # Colab
    vru_min_gap_m: float = 12.0
    vru_near_path_speed_kmh: float = 20.0
    vru_near_path_m: float = 40.0
    vru_caution_lateral_m: float = 6.0    # VRU this close to the path (laterally) caps speed
    vru_yield_margin_s: float = 2.0       # yield if the VRU will be in the corridor within arrival +/- margin
    corridor_half_width_m: float = 1.65
    lead_max_range_m: float = 50.0
    fcw_ttc_s: float = 3.2
    partial_brake_ttc_s: float = 2.6
    full_brake_ttc_s: float = 0.9
    vru_ttc_factor: float = 1.3
    partial_brake: float = -0.5
    aeb_release_frames: int = 3           # consecutive valid clear frames required to release AEB/HOLD
    aeb_release_margin_m: float = 0.5     # extra clearance beyond stopping distance before clear counts
    aeb_hold_brake_cmd: float = -0.6      # firm brake-hold command when stopped (zero creep)
    safety_sector_deg: float = 4.5        # raw-LiDAR safety net half-angle
    stale_degraded_s: float = 0.3
    stale_mrm_s: float = 1.5
    degraded_speed_kmh: float = 25.0
    mrm_decel_cmd: float = -0.3
    throttle_max: float = 0.5
    lateral_law: str = "pure_pursuit"     # "pure_pursuit" | "colab" (1.5 x heading error; valid <= ~20 km/h)
    stop_decel_mps2: float = 2.0          # stop-line approach profile (camera-perceived signals, road end)
    # Optional kinematic ACC cap: target <= v_lead + sqrt(2 a (range - gap)); the lead counts as stationary
    # until its fused speed is known. None = original range-only law (MetaDrive default).
    lead_comfort_decel_mps2: float | None = None
    # Optional path-aware LiDAR safety net: raw returns within this half-width of the planned path's arc
    # (instead of the straight +-safety_sector_deg cone, which looks across the inside of tight curves).
    safety_net_path_half_width_m: float | None = None
    stop_margin_m: float = 1.5
    # Speed-tracking lag allowance for the stop profile: v*t_lag + v^2/(2a) = d - margin. 0 = original profile.
    stop_lag_s: float = 0.0
    # Stopping-distance AEB on CLOSING speed (fall back to ego speed when unknown). With ego speed, the
    # ACC following gap lies inside the AEB envelope above ~30 km/h and normal following triggers AEB.
    aeb_relative_speed: bool = True
    physical_aeb: bool = False  # simulator: require physical swept LiDAR evidence for camera/TTC full braking
    # Optional steering slew-rate limit (normalised steer units per second) to damp left/right wobble.
    max_steer_rate: float | None = None
    baseline: BaselineParams = field(default_factory=BaselineParams)

    @classmethod
    def colab_profile(cls) -> "DecisionParams":
        """Speed envelope of the Colab baseline (max 20 km/h, 15 km/h on curves)."""
        return cls(set_speed_kmh=20.0, speed_limit_kmh=20.0, curve_mode="fixed", curve_speed_kmh=15.0,
                   throttle_max=0.35, lateral_law="colab", aeb_relative_speed=False)

    def as_dict(self) -> dict:
        return asdict(self)


def vru_like(o: dict) -> bool:
    """Camera VRU, or any LiDAR-only / mislabelled object that MOVES like a pedestrian
    (walking pace or clear lateral motion). Raw labels on synthetic frames are unreliable
    (a crossing pedestrian was labelled bicycle/animal/traffic_signal before 'pedestrian')."""
    if o["category"] == VRU:
        # Motorcycles follow vehicle ACC margins even at standstill. Their
        # crossing conflicts are handled by the independent swept-path channels.
        sp = o.get("speed_mps")
        return o.get("class") != "motorcycle" and (o.get("class") in ("pedestrian", "person") or sp is None or sp < 4.0)
    if o["category"] not in (UNCLASSIFIED, TRAFFIC_CONTROL):
        return False
    sp = o.get("speed_mps")
    if sp is None:
        return False
    ext = o.get("extent_m")
    if ext is not None and ext > 1.2:          # LiDAR footprint too large for a person (slow car in a jam)
        return False
    lateral_motion = o.get("rel_vy") is not None and abs(o["rel_vy"]) > 0.5
    return 0.5 < sp < 3.0 or (lateral_motion and sp < 6.0)


def _is_valid_lidar(cloud) -> bool:
    if cloud is None:
        return False
    arr = np.asarray(cloud, dtype=float)
    if arr.ndim != 1 or arr.size == 0:
        return False
    return bool(np.isfinite(arr).all() and arr.min() >= 0.0 and arr.max() <= 1.001)


def path_net_range(cloud: np.ndarray, path_ego: np.ndarray, half_width: float, max_range: float,
                   front_m: float = 0.0) -> float:
    """Nearest valid raw LiDAR return inside the planned path's full swept polyline corridor.
    Invalid/empty/non-finite scans fail safe by returning 0.0 (never treated as an empty road)."""
    if not _is_valid_lidar(cloud):
        return 0.0
    arr = np.asarray(cloud, dtype=float)
    n = len(arr)
    idx = np.nonzero(arr < 0.999)[0]
    if not len(idx):
        return max_range
    d = arr[idx] * max_range
    a = idx * (2 * np.pi / n)
    x, y = d * np.cos(a), d * np.sin(a)
    # A turn can project a return under the current front bumper to station
    # zero. Check the occupied front half of the body before the path sweep.
    if front_m > 0 and ((x >= 0.) & (x <= front_m) & (np.abs(y) <= half_width)).any():
        return 0.0
    if path_ego is None or len(path_ego) < 2:
        inside = (x > 0.0) & (np.abs(y) <= half_width)
        return float(d[inside].min()) if inside.any() else max_range
    path = np.asarray(path_ego, dtype=float)
    seg = np.diff(path, axis=0)
    seg_len = np.hypot(seg[:, 0], seg[:, 1])
    keep = seg_len >= 1e-6
    if not keep.any():
        inside = (x > 0.0) & (np.abs(y) <= half_width)
        return float(d[inside].min()) if inside.any() else max_range
    seg_a = path[:-1][keep]
    L = seg_len[keep]
    u = seg[keep] / L[:, None]
    s_start = np.concatenate([[0.0], np.cumsum(L[:-1])])
    # Project each return onto every polyline segment; clamp strictly to [0, L] so
    # off-path walls beyond a turn or objects behind ego are never swept in.
    pts = np.column_stack([x, y])
    delta = pts[:, None, :] - seg_a[None, :, :]
    t_proj = np.clip((delta * u[None, :, :]).sum(axis=2), 0.0, L[None, :])
    rel = delta - u[None, :, :] * t_proj[..., None]
    lat = np.hypot(rel[..., 0], rel[..., 1])
    s_hit = s_start[None, :] + t_proj
    best_i = np.argmin(lat, axis=1)
    k = np.arange(len(pts))
    min_lat = lat[k, best_i]
    best_s = s_hit[k, best_i]
    inside = (min_lat <= half_width) & (best_s > 0.0)
    return float(best_s[inside].min()) if inside.any() else max_range


def path_curvatures(path_ego: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Station and smoothed absolute curvature along a sampled path."""
    if path_ego is None or len(path_ego) < 3:
        return np.empty(0), np.empty(0)
    d = np.diff(path_ego, axis=0)
    seg = np.hypot(d[:, 0], d[:, 1])
    s = np.concatenate([[0], np.cumsum(seg)])
    hd = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    # Estimate curvature over a physical window, making the result independent
    # of the sampling interval and rounded polyline vertices.
    mids = (s[:-1] + s[1:]) * .5
    if len(mids) < 2:
        return np.empty(0), np.empty(0)
    lo = np.maximum(mids[0], mids - 1.5)
    hi = np.minimum(mids[-1], mids + 1.5)
    k = np.abs(np.interp(hi, mids, hd) - np.interp(lo, mids, hd)) / np.maximum(hi - lo, 1e-3)
    return mids, k


def path_max_curvature(path_ego: np.ndarray, within_m: float) -> float:
    mids, k = path_curvatures(path_ego)
    mask = mids <= within_m
    return float(k[mask].max()) if mask.any() else 0.0


class DecisionEngine:
    def __init__(self, params: DecisionParams | None = None, dt: float = 0.04):
        self.p = params or DecisionParams()
        bp = BaselineParams(**{**asdict(self.p.baseline), "throttle_max": self.p.throttle_max,
                               "max_speed_kmh": max(self.p.set_speed_kmh, self.p.speed_limit_kmh)})
        self.ctrl = BaselineController(bp, dt=dt)
        self.state = CRUISE
        self.aeb_state = "IDLE"          # backward-compatible: "IDLE" | "ACTIVE" | "HOLD"
        self.aeb_phase = "IDLE"          # 7-state: IDLE | ARMED | WARNING | PARTIAL_BRAKING | FULL_AEB | HOLD | SAFE_RELEASE
        self.aeb_clear_frames = 0
        self.aeb_latched_source: str | None = None

    def reset(self, steer: float = 0.0, throttle: float = 0.0) -> None:
        self.ctrl.reset(steer=steer, throttle=throttle)
        self.state = CRUISE
        self.aeb_state = "IDLE"
        self.aeb_phase = "IDLE"
        self.aeb_clear_frames = 0
        self.aeb_latched_source = None

    # ------------------------------------------------------------------ helpers
    def select_lead(self, scene: dict | None, include_cut_ins: bool = True):
        """Nearest in-path object; with include_cut_ins, adjacent vehicles cutting in also count
        (used for ACC following only, never for emergency braking)."""
        if not scene:
            return None
        cands = [o for o in scene["objects"] if o["zone"] == IN_PATH and not o.get("unconfirmed") and o["range_m"] is not None
                 and o["x"] > 0 and o["range_m"] <= self.p.lead_max_range_m]
        if include_cut_ins:
            cands += [o for o in scene["objects"] if o.get("cut_in") and not o.get("unconfirmed") and o["range_m"] is not None
                      and 4.0 < o["x"] < 40]          # ahead of the ego's front bumper, not alongside
        return min(cands, key=lambda o: o["range_m"]) if cands else None

    def _steer(self, agent, v: float, lane, next_lane):
        if self.p.lateral_law == "colab":
            return self.ctrl.steering(agent.position, agent.heading_theta, v, lane, next_lane)
        # pure pursuit on the same lookahead target: delta = atan(2 L sin(alpha) / Ld)
        from avsim.control.baseline import lookahead_target, wrap_angle
        target, s, lateral, ld = lookahead_target(agent.position, v, lane, next_lane, self.ctrl.p)
        # A long chord cuts across the inside kerb. Track tight junction
        # arcs locally and allow the wheel to follow the browser actuator.
        tight = any(start - ld <= s <= end for start, end in getattr(lane, "left_bends", ()))
        if tight:
            ld = min(ld, 3.25)
            target = lane.position(s + ld, 0)
        d = target - np.asarray(agent.position, dtype=float)
        alpha = wrap_angle(math.atan2(d[1], d[0]) - agent.heading_theta)
        dist = max(float(np.hypot(*d)), 1e-3)
        wb = float(getattr(agent, "FRONT_WHEELBASE", 1.05) + getattr(agent, "REAR_WHEELBASE", 1.42))
        delta = math.atan2(2 * wb * math.sin(alpha), dist)
        raw = float(np.clip(delta / math.radians(agent.max_steering), -1.0, 1.0))
        c = self.ctrl
        steer = c.w_steer * c.prev_steer + (1 - c.w_steer) * raw
        if self.p.max_steer_rate is not None and c.dt > 0:
            max_step = (2.4 if tight else self.p.max_steer_rate) * c.dt
            steer = float(np.clip(steer, c.prev_steer - max_step, c.prev_steer + max_step))
        c.prev_steer = steer
        return steer, dict(s=s, lateral=lateral, lookahead=ld, heading_error=alpha, target=target.tolist())

    def cruise_target_kmh(self, lane, path_ego, speed_mps: float) -> tuple[float, str]:
        p = self.p
        target, reason = min(p.set_speed_kmh, p.speed_limit_kmh), "set_speed"
        if p.curve_mode == "fixed":
            if lane.state()["is_curve"] and p.curve_speed_kmh < target:
                target, reason = p.curve_speed_kmh, "curve"
        else:
            preview = max(speed_mps ** 2 / (2 * 1.4) + p.curve_preview_extra_m, 28.0)
            if p.physical_aeb:
                stations, curv = path_curvatures(path_ego)
                # Predictive speed reduction for tight left turns above 50 km/h:
                # reserve a 10 m entry buffer and decelerate smoothly at 1.8 m/s^2 so the car
                # settles into the arc without overshooting or triggering kerb protection.
                valid = (stations <= preview) & (curv > 1e-4)
                if valid.any():
                    speed_sq = p.max_lat_accel / curv[valid] + 2 * 1.8 * np.maximum(stations[valid] - 10., 0.)
                    cap = float(np.sqrt(speed_sq.min()) * 3.6)
                    if cap < target:
                        target, reason = cap, "curve"
                return target, reason
            k = path_max_curvature(path_ego, preview)
            if k > 1e-4:
                v_curve = math.sqrt(p.max_lat_accel / k) * 3.6
                if v_curve < target:
                    target, reason = v_curve, "curve"
        return target, reason

    # ------------------------------------------------------------------ main
    def act(self, agent, lane, scene: dict | None, path_ego, lidar_cloud, perception_age_s: float | None,
            dt: float, stop_constraint: tuple[float, str] | None = None) -> tuple[tuple[float, float], dict]:
        """stop_constraint: optional (distance to a stop line from the front bumper in m, reason), e.g. from
        the camera signal planner; the target speed follows a comfortable stopping profile to that line."""
        p = self.p
        self.ctrl.set_dt(dt)
        nav = agent.navigation
        from avsim.control.baseline import select_next_lane
        next_lane = select_next_lane(nav.current_lane, nav.next_ref_lanes) if nav.next_ref_lanes else None
        v = float(agent.speed_km_h) / 3.6
        steer, sdbg = self._steer(agent, v, nav.current_lane, next_lane)

        target, reason = self.cruise_target_kmh(lane, path_ego, v)
        if stop_constraint is not None:
            d_stop, why = stop_constraint
            a, tl = p.stop_decel_mps2, p.stop_lag_s
            v_stop = (math.sqrt((a * tl) ** 2 + 2 * a * max(d_stop - p.stop_margin_m, 0.0)) - a * tl) * 3.6
            if v_stop < target:
                target, reason = v_stop, why
        lead = self.select_lead(scene)                              # ACC (includes cut-ins)
        hazard = self.select_lead(scene, include_cut_ins=False)    # AEB (in-path only)
        lead_range = float("inf")
        is_vru = False
        if lead is not None:
            is_vru = vru_like(lead)
            gap = p.vru_min_gap_m if is_vru else p.min_gap_m
            lead_range = float(lead["range_m"])
            if p.physical_aeb and lead.get("cut_in") and lead.get("y") is not None:
                # The far corner can be first into the corridor. Budget for
                # the nearer part of the merging vehicle in ACC as well.
                lead_range = min(lead_range, math.hypot(lead["x"], lead["y"]))
            follow = float(np.clip((lead_range - gap) / p.time_headway_s * 3.6, 0.0, target))
            if p.lead_comfort_decel_mps2:
                closing = lead.get("closing_mps")
                v_lead = max(v - closing, 0.0) if closing is not None else 0.0
                v_kin = (v_lead + math.sqrt(2 * p.lead_comfort_decel_mps2 * max(lead_range - gap, 0.0))) * 3.6
                follow = min(follow, v_kin)
            if follow < target:
                target, reason = follow, ("cut_in" if lead.get("cut_in") and lead["zone"] != IN_PATH
                                          else "lead_vru" if is_vru else "lead")
        hazard_range = float(hazard["range_m"]) if hazard is not None else float("inf")
        # Vulnerable road users near the path: caution speed, and yield to predicted crossings
        yield_to = None
        if scene:
            for o in scene["objects"]:
                if o.get("unconfirmed") or not vru_like(o) or o["range_m"] is None or o["x"] is None or o["x"] <= 0 \
                        or o["range_m"] > p.vru_near_path_m or o["path_lateral"] is None:
                    continue
                lat = abs(o["path_lateral"])
                if p.physical_aeb:
                    if o.get("zone") != IN_PATH and (lat > 3.0 or o["range_m"] > 18.0):
                        continue
                if lat < p.vru_caution_lateral_m and p.vru_near_path_speed_kmh < target:
                    target, reason = p.vru_near_path_speed_kmh, "vru_near_path"
                if o.get("rel_vy") is None:
                    continue
                toward = float(-np.sign(o["path_lateral"]) * o["rel_vy"])
                if toward > 0.2 and lat > p.corridor_half_width_m:
                    t_enter = (lat - p.corridor_half_width_m) / toward
                    t_exit = (lat + p.corridor_half_width_m) / toward
                    t_arrive = o["x"] / max(v, 0.5)
                    if t_enter <= t_arrive + p.vru_yield_margin_s and t_exit >= t_arrive - 1.0:
                        if yield_to is None or o["x"] < yield_to["x"]:
                            yield_to = o
        if yield_to is not None:
            follow = float(np.clip((yield_to["x"] - p.vru_min_gap_m) / p.time_headway_s * 3.6, 0.0, target))
            if follow < target:
                target, reason = follow, "yield_vru"

        # perception health
        state = None
        if perception_age_s is None or perception_age_s > p.stale_degraded_s:
            if perception_age_s is None or perception_age_s > p.stale_mrm_s:
                state = MRM
                target, reason = 0.0, "perception_lost"
            else:
                state = DEGRADED
                if p.degraded_speed_kmh < target:
                    target, reason = p.degraded_speed_kmh, "perception_degraded"

        # independent raw-LiDAR safety net (full swept planned-path corridor)
        lidar_valid = _is_valid_lidar(lidar_cloud)
        if not lidar_valid:
            net_range = 0.0
        else:
            cloud = np.asarray(lidar_cloud, dtype=float)
            if p.safety_net_path_half_width_m and path_ego is not None and len(path_ego) > 2:
                net_range = path_net_range(cloud, path_ego, p.safety_net_path_half_width_m, p.baseline.lidar_range_m,
                                           front_m=2.12 if p.physical_aeb else 0.0)
            else:
                from avsim.control.baseline import sector_rays
                left, right = sector_rays(len(cloud), p.safety_sector_deg)
                net_range = float(np.concatenate([cloud[-right:], cloud[:left]]).min() * p.baseline.lidar_range_m)
        aeb_range = min(hazard_range, net_range)
        # the safety-net return also bounds the ACC target (prevents brake/accelerate chatter)
        if lidar_valid and net_range < p.baseline.lidar_range_m * 0.999:
            follow = float(np.clip((net_range - p.min_gap_m) / p.time_headway_s * 3.6, 0.0, target))
            if follow < target:
                target, reason = follow, "lidar_safety_net"

        aeb_source = None
        stop_h = self.ctrl.stopping_distance(v)
        stop_n = stop_h
        if not lidar_valid:
            throttle, ldbg = self.ctrl.longitudinal(v * 3.6, float("inf"), nav.current_lane, target_kmh=0.0)
            throttle = -1.0
            aeb_source = "lidar_invalid"
            ldbg["stopping_distance"] = stop_h
        elif p.aeb_relative_speed:
            throttle, ldbg = self.ctrl.longitudinal(v * 3.6, float("inf"), nav.current_lane, target_kmh=target)
            closing = hazard.get("closing_mps") if hazard is not None else None
            v_h = max(closing, 0.0) if closing is not None else v
            stop_h = self.ctrl.stopping_distance(v_h)
            same_obj = hazard is not None and abs(net_range - hazard_range) < 2.0
            stop_n = self.ctrl.stopping_distance(v if p.physical_aeb else v_h if same_obj else v)
            if hazard_range <= stop_h and (not p.physical_aeb or net_range <= stop_n + .3):
                aeb_source = "stopping_distance"
            elif net_range <= stop_n:
                aeb_source = "lidar_safety_net"
            if aeb_source:
                throttle = -1.0
            ldbg["stopping_distance"] = stop_h
        else:
            throttle, ldbg = self.ctrl.longitudinal(v * 3.6, aeb_range, nav.current_lane, target_kmh=target)
            if ldbg["aeb"]:
                aeb_source = "lidar_safety_net" if net_range < hazard_range else "stopping_distance"
        # TTC stages on the in-path hazard only
        ttc = hazard.get("ttc_s") if hazard else None
        if hazard is not None:
            is_vru = vru_like(hazard)
        stage = None
        if ttc is not None:
            f = p.vru_ttc_factor if is_vru else 1.0
            if ttc < p.full_brake_ttc_s * f:
                stage = "full" if not p.physical_aeb or net_range <= stop_n + .3 else "partial"
            elif ttc < p.partial_brake_ttc_s * f:
                stage = "partial"
            elif ttc < p.fcw_ttc_s * f:
                stage = "warning"
        if stage == "full" and throttle > -1.0:
            throttle, aeb_source = -1.0, aeb_source or "ttc"
        elif stage == "partial" and throttle > p.partial_brake:
            throttle = p.partial_brake
        if state == MRM and throttle > p.mrm_decel_cmd:
            throttle = p.mrm_decel_cmd

        # AEB latch, HOLD at standstill, and consecutive-valid-clear safe release.
        raw_aeb = (aeb_source is not None) or (stage == "full")
        standstill = v < 0.15
        rel_margin = p.aeb_release_margin_m
        haz_clear = (
            lidar_valid
            and (p.physical_aeb or hazard_range > stop_h + rel_margin)
            and net_range > stop_n + rel_margin
            and stage != "full"
        )
        aeb_active_out = False
        if not lidar_valid:
            # Invalid LiDAR always forces immediate fail-safe braking and resets clear counter.
            self.aeb_state = "ACTIVE"
            self.aeb_phase = "FULL_AEB"
            self.aeb_clear_frames = 0
            self.aeb_latched_source = "lidar_invalid"
            throttle = -1.0
            aeb_active_out = True
            aeb_source = "lidar_invalid"
        elif raw_aeb:
            self.aeb_clear_frames = 0
            self.aeb_latched_source = aeb_source or "ttc"
            if standstill:
                # Vehicle is already stopped: hold brakes firmly instead of firing moving AEB.
                self.aeb_state = "HOLD"
                self.aeb_phase = "HOLD"
                throttle = min(throttle, p.aeb_hold_brake_cmd)
                aeb_active_out = False
                aeb_source = None
            else:
                self.aeb_state = "ACTIVE"
                self.aeb_phase = "FULL_AEB"
                throttle = -1.0
                aeb_active_out = True
        elif self.aeb_state in ("ACTIVE", "HOLD"):
            if haz_clear:
                self.aeb_clear_frames += 1
                if self.aeb_clear_frames >= p.aeb_release_frames:
                    self.aeb_state = "IDLE"
                    self.aeb_phase = "IDLE"
                    self.aeb_clear_frames = 0
                    self.aeb_latched_source = None
                elif standstill:
                    self.aeb_state = "HOLD"
                    self.aeb_phase = "SAFE_RELEASE"
                    throttle = min(throttle, p.aeb_hold_brake_cmd)
                    aeb_active_out = False
                else:
                    # Single-frame dropout while moving: stay latched at full brake.
                    self.aeb_state = "ACTIVE"
                    self.aeb_phase = "SAFE_RELEASE"
                    throttle = -1.0
                    aeb_active_out = True
                    aeb_source = self.aeb_latched_source
            else:
                self.aeb_clear_frames = 0
                if standstill:
                    self.aeb_state = "HOLD"
                    self.aeb_phase = "HOLD"
                    throttle = min(throttle, p.aeb_hold_brake_cmd)
                    aeb_active_out = False
                else:
                    self.aeb_state = "ACTIVE"
                    self.aeb_phase = "FULL_AEB"
                    throttle = -1.0
                    aeb_active_out = True
                    aeb_source = self.aeb_latched_source
        else:
            if stage == "partial":
                self.aeb_phase = "PARTIAL_BRAKING"
            elif stage == "warning":
                self.aeb_phase = "WARNING"
            elif hazard is not None or yield_to is not None or net_range < p.baseline.lidar_range_m * 0.999:
                self.aeb_phase = "ARMED"
            else:
                self.aeb_phase = "IDLE"

        self.ctrl.prev_throttle = throttle

        if aeb_active_out:
            self.state = AEB
        elif self.aeb_state == "HOLD":
            self.state = STOP_HOLD
        elif state is not None:
            self.state = state
        elif v < 0.3 and target < 0.5:
            self.state = STOP_HOLD
        elif (stop_constraint is not None and reason == stop_constraint[1]) or reason.startswith("lead") or reason.startswith("signal") or reason.startswith("turn") or reason in (
                "controlled_stop",
                "vru_near_path", "yield_vru", "cut_in", "lidar_safety_net", "road_end"):
            self.state = FOLLOW
        else:
            self.state = CRUISE
        return (float(steer), float(throttle)), {
            "state": self.state, "target_kmh": round(target, 2), "reason": reason,
            "lead_id": lead["id"] if lead else None, "lead_range_m": round(lead_range, 2) if lead else None,
            "lead_category": lead["category"] if lead else None, "lead_ttc_s": ttc,
            "hazard_range_m": round(hazard_range, 2) if hazard is not None else None,
            "yield_to": yield_to["id"] if yield_to else None,
            "ttc_stage": stage, "aeb": aeb_active_out, "aeb_source": aeb_source,
            "aeb_state": self.aeb_state, "aeb_phase": self.aeb_phase, "aeb_clear_frames": self.aeb_clear_frames,
            "lidar_safety_net_m": round(net_range, 2),
            "stopping_distance_m": round(ldbg["stopping_distance"], 2),
            "lookahead_m": round(sdbg["lookahead"], 2),
        }
