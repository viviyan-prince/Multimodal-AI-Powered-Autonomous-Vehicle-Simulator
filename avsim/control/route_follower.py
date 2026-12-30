"""Navigation route following for the Three.js autopilot on the v2 city map (junction paths + junction controls).

The browser plans the route (shortest time over lanes, junction paths and lane changes) and sends it as legs:
one leg per road segment the car drives along, with the lane the car must be in at the end of the leg and how
it leaves the leg (a junction path, the successor lane, or the destination). This module turns the current leg
and the next few into a temporary route lane (MetaDrive PolyLane, as the turn planner does): the existing
DecisionEngine steers along it (pure pursuit, curvature speed limit, ACC / AEB on the route path) and the
camera signal planner sees the mapped signal stop lines on it.

Safety rules (PERCEIVED objects + the static HD map only; never simulator ground truth):
- Lane change only when no perceived object occupies the target lane from 12 m behind to 20 m ahead and there
  is room before the junction. Otherwise the car stays in its lane and the route reports `missed` (the browser
  reroutes from the car's actual position).
- Junction controls from the HD map:
  signal     -> camera signal planner (stop lines on the route segment)
  stop       -> full stop at the line (>= 1 s at standstill), then go only when the junction box is clear and no
                perceived vehicle approaches on the priority road
  give_way   -> stop at the line only while such a conflict is perceived
  roundabout -> stop at the entry line while a perceived vehicle circulates towards the entry
  right turns across oncoming traffic (any control) -> yield while a perceived oncoming vehicle approaches
- Destination: controlled stop at the destination point, then `arrived`.
Single junction turns (turn_left / turn_right commands) use the same machinery with a one-junction route.
"""
from __future__ import annotations

import math

import numpy as np

from avsim.control.turn_planner import PolyLane, RouteSegment
from avsim.perception.class_map import UNCLASSIFIED, VEHICLE
from avsim.fusion.lidar import THREE_LIDAR_RANGE_M, lidar_points, visible_samples
from avsim.sim.lanes import ego_to_world, world_to_ego
from avsim.sim.threejs_map import StraightLane, _wrap

HORIZON_M = 260.0          # route lane length ahead of the car
STOP_LINE_TOL = 3.0        # stop-sign: standstill within this distance of the line counts as a stop
STOP_WAIT_S = 1.0


def _left_path(c, junction, lane):
    """Fit a tangent quarter circle between the two kerb-offset travel lines.

    Keep the map's entry/exit stations so route legs, stop lines and lane changes
    still refer to the same coordinates. Blend the offsets on the adjacent lanes.
    """
    h = lane.heading_theta_at(c["s_from"])
    f = np.array([math.cos(h), math.sin(h)])
    left = np.array([-f[1], f[0]])
    a, b = c["pts"][[0, -1]]
    centre = np.asarray(junction["centre"])
    half = np.asarray(junction["half"])
    # At 45 degrees the inside edge is closest to the kerb. Reserve
    # half the car width plus tracking error, including on narrow exits.
    radius = 4.85  # above 2.64 / tan(0.61), the minimum steering radius
    setback = radius * (1 - math.sqrt(0.5)) + (0.89 + 0.95) * math.sqrt(0.5)
    entry = max(0., setback - (abs(left) @ half - (a - centre) @ left))
    exit_shift = max(0., setback - (abs(f) @ half + (b - centre) @ f))
    a = a - left * entry
    b = b + f * exit_shift
    corner = a + f * ((b - a) @ f)
    origin = corner - f * radius + left * radius
    theta = np.linspace(0, math.pi / 2, 17)[:, None]
    arc = origin + radius * (np.sin(theta) * f - np.cos(theta) * left)
    return {**c, "pts": np.vstack([a, arc, b]), "entry_shift": entry, "exit_shift": exit_shift}


class _NoRoadEnd:
    """`seg.next` stand-in: the route lane continues (no road-end stop at the horizon)."""
    lanes: list = []


class RouteFollower:
    def __init__(self, tmap, data: dict):
        self.map = tmap
        self.lane_by_id = {ln.id: ln for seg in tmap.segments.values() for ln in seg.lanes}
        self.seg_of = {ln.id: seg for seg in tmap.segments.values() for ln in seg.lanes}
        self.raw_seg = {d["id"]: d for d in data.get("segments", [])}
        self.junctions = {j["id"]: j for j in data.get("junctions", [])}
        self.conns = {}
        for c in data.get("connectors", []):
            c = {**c, "pts": np.asarray(c["pts"], dtype=float)}
            junction = self.junctions.get(c["junction"])
            if c["turn"] == "left" and junction and junction["type"] != "roundabout" and "half" in junction:
                c = _left_path(c, junction, self.lane_by_id[c["from"]])
            self.conns[c["id"]] = c
        self.conns_from: dict[str, list] = {}
        for c in self.conns.values():
            self.conns_from.setdefault(c["from"], []).append(c)
        self.connector_lanes = {cid: PolyLane(c["pts"], 3.5, cid) for cid, c in self.conns.items()}
        self.connector_bounds = {cid: (p.p.min(axis=0) - 4., p.p.max(axis=0) + 4.) for cid, p in self.connector_lanes.items()}

        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self):
        self.route_id = None
        self.legs: list[dict] = []
        self.k = 0                      # current leg
        self.kind = None                # "nav" | "turn"
        self.state, self.reason, self.direction = "idle", "", None
        self.lc = None                  # active lane change (from_id, to_id, s0, s1)
        self.passing = None             # (origin lane, right lane, return station, observed end, change length)
        self.lane_now = None
        self.path = None                # (seg wrapper, PolyLane, meta)
        self.path_key = None
        self.on_conn = None             # connector the car is on
        self.released: set = set()      # junctions released (stop done / gap found)
        self.stop_times = {}
        self.dest_left = None
        self.yielding = None
        self.missed = 0
        self.turn_req = None
        self.maneuver_gate = None

    @property
    def active(self) -> bool:
        return self.state in ("approach", "turning", "following", "gap", "arriving")

    def covers(self, pos, h: float) -> bool:
        """True while the car is on the active route lane (the lane follower does not need a map lane then)."""
        if not self.active or self.path is None:
            return False
        poly = self.path[1]
        s, lat = poly.local_coordinates(pos)
        return -1.0 <= s <= poly.length + 1.0 and abs(lat) < 2.0 and abs(_wrap(h - poly.heading_theta_at(min(max(s, 0.0), poly.length)))) < 0.6

    def status(self) -> dict:
        leg = self.legs[self.k] if self.legs and self.k < len(self.legs) else None
        overtake = None
        if self.passing is not None:
            overtake = "passing" if self.lc is None else ("right" if self.lc[1] == self.passing[1] else "left")
        return {"state": self.state, "direction": self.direction, "reason": self.reason,
                "overtake": overtake,
                "yielding": self.yielding is not None, "yield_reason": self.yielding, "route_id": self.route_id,
                "leg": self.k, "legs": len(self.legs), "segment": leg["seg"] if leg else None,
                "dest_m": None if self.dest_left is None else round(self.dest_left, 1), "missed": self.missed,
                "junction": None}

    # ------------------------------------------------------------------ requests
    def set_route(self, route: dict | None, autopilot: bool) -> None:
        """Browser navigation route {id, legs:[{seg, lane, s_end, exit:{conn|next|dest}}]} (None = no route)."""
        rid = None if not route else route.get("id")
        if autopilot and (self.on_conn is not None or self.passing is not None):
            return  # a route update must not discard a committed junction trajectory
        if rid == self.route_id and (rid is None or self.kind == "nav"):
            return
        if route is None:
            if self.kind == "nav":
                self.reset()
            return
        self.reset()
        self.route_id, self.kind, self.legs = rid, "nav", list(route.get("legs") or [])
        self.state = "following" if autopilot else "standby"
        self.reason = "" if autopilot else "autopilot not engaged"

    def match_connector(self, pos, h: float, loc=None):
        """Find a directed connector from position and heading, preferring route legs."""
        candidates = []
        planned = {leg["exit"].get("conn") for leg in self.legs[self.k:]}
        for cid, poly in self.connector_lanes.items():
            lo, hi = self.connector_bounds[cid]
            if not (lo[0] <= pos[0] <= hi[0] and lo[1] <= pos[1] <= hi[1]):
                continue
            if np.min(np.linalg.norm(poly.p - pos, axis=1)) > 4.0:
                continue
            station, lat = poly.local_coordinates(pos)
            if not .8 <= station <= poly.length - .5 or abs(lat) > 1.65:
                continue
            err = abs(_wrap(h - poly.heading_theta_at(station)))
            if err > .55:
                continue
            if loc is not None and abs(loc[3]) < .75 and cid not in planned:
                continue
            candidates.append((abs(lat) + 2 * err + (0 if cid in planned else 1.5), poly.length - station, cid))
        return min(candidates)[2] if candidates else None

    def adopt_connector(self, pos, h: float, loc=None) -> bool:
        """Resume a directed junction path when engaged mid-turn or on a ring."""
        if self.on_conn is not None and self.active:
            return self.covers(pos, h)
        if self.covers(pos, h):
            return True
        cid = self.match_connector(pos, h, loc)
        if cid is None:
            return False
        planned = {leg["exit"].get("conn"): k for k, leg in enumerate(self.legs) if k >= self.k}
        c = self.conns[cid]
        if cid in planned and planned[cid] + 1 < len(self.legs):
            self.k = planned[cid]
        else:
            self.reset()
            to = self.lane_by_id[c["to"]]
            self.kind, self.route_id = "cruise", f"resume:{cid}"
            self.legs = [dict(seg=self.seg_of[c["from"]].id, lane=c["from"], s_end=c["s_from"], exit={"conn": cid}),
                         dict(seg=self.seg_of[to.id].id, lane=to.id, s_end=min(to.length, c["s_to"] + 40),
                              exit={"end": True}, s_done=min(to.length - 1, c["s_to"] + 12))]
        self.on_conn, self.lane_now = c, self.lane_by_id[c["from"]]
        self.state, self.reason, self.path, self.path_key = "turning", "resumed junction path", None, None
        self.lc = None
        self.released.add(c["junction"])
        return True

    def request_turn(self, direction: str | None, seg, lane, pos, v: float, front_m: float, autopilot: bool):
        """Single junction turn (turn_left / turn_right): next reachable junction with that movement."""
        if autopilot and self.passing is not None:
            return
        if direction == self.turn_req:
            return
        self.turn_req = direction
        if self.kind == "nav":
            return                                          # the navigation route decides the turns
        if direction is None:
            if self.kind == "turn" and self.state in ("approach", "gap", "following"):
                self.reset(); self.state, self.reason = "cancelled", "driver"
            return
        self.reset(); self.turn_req = direction; self.direction = direction
        if not autopilot:
            self.state, self.reason = "rejected", "autopilot not engaged"
            return
        need = v * v / (2 * 2.0) + 10.0 + front_m
        best = None
        for ln in seg.lanes:
            s_here = ln.local_coordinates(pos)[0]
            for c in self.conns_from.get(ln.id, []):
                if c["turn"] != direction or c["s_from"] - s_here < need:
                    continue
                # prefer the nearest junction, then the lane the car is already in
                key = (round(c["s_from"] - s_here, 0) // 20, ln.id != lane.id)
                if best is None or key < best[0]:
                    best = (key, c)
        if best is None:
            self.state, self.reason = "rejected", f"no {direction} turn reachable ahead on this road"
            return
        c = best[1]
        to = self.lane_by_id[c["to"]]
        self.kind, self.route_id = "turn", f"turn:{c['id']}"
        self.legs = [{"seg": seg.id, "lane": c["from"], "s_end": c["s_from"], "exit": {"conn": c["id"]}},
                     {"seg": self.seg_of[to.id].id, "lane": to.id, "s_end": min(to.length, c["s_to"] + 40.0),
                      "exit": {"end": True}, "s_done": min(to.length - 1.0, c["s_to"] + 12.0)}]
        self.state, self.reason = "approach", ""
        self.junction_id = c["junction"]

    def cruise(self, seg, lane, pos, v: float, autopilot: bool) -> None:
        """No navigation route and no turn request: drive on through the next junction (straight on where possible),
        so its stop / give-way / roundabout / priority / signal rules and the cross-traffic checks still apply."""
        if not autopilot or self.turn_req is not None or lane is None:
            return
        if self.kind in ("nav", "turn") and self.state not in ("idle", "done", "cancelled", "rejected", "arrived"):
            return
        if self.kind == "cruise" and self.state in ("approach", "gap", "turning", "following"):
            return
        # Straight-through movements are the lane itself (it runs on through the junction), so the usual case is a
        # 160 m stretch of this lane with every stop line / control on it. A lane that ends at a junction (T-junction)
        # takes its own junction path: straight, else left, else right. A lane ending at the city edge is left to the
        # lane follower (its road-end stop).
        s_here = lane.local_coordinates(pos)[0]
        self.reset()
        self.kind, self.direction = "cruise", None
        terminal = [c for c in self.conns_from.get(lane.id, [])
                    if lane.length - c["s_from"] < 2.0 and c["s_from"] >= s_here - 1.0]
        if lane.length - s_here > 60.0 and not (terminal and lane.length - s_here < 165.0):
            s_end = min(lane.length - 0.5, s_here + 160.0)
            self.route_id = f"cruise:{lane.id}:{int(s_here)}"
            self.legs = [{"seg": seg.id, "lane": lane.id, "s_end": s_end, "exit": {"end": True}, "s_done": min(s_here + 90.0, s_end - 10.0)}]
            self.state, self.reason = "approach", ""
            return
        rank = {"straight": 0, "left": 1, "right": 2}
        cands = terminal or [c for c in self.conns_from.get(lane.id, []) if c["s_from"] - s_here >= -0.8]
        if not cands:
            self.reset()
            return
        c = min(cands, key=lambda q: (round(q["s_from"] - s_here) // 10, rank.get(q["turn"], 3)))
        to = self.lane_by_id[c["to"]]
        self.route_id = f"cruise:{c['id']}"
        self.legs = [{"seg": seg.id, "lane": lane.id, "s_end": c["s_from"], "exit": {"conn": c["id"]}},
                     {"seg": self.seg_of[to.id].id, "lane": to.id, "s_end": min(to.length, c["s_to"] + 40.0),
                      "exit": {"end": True}, "s_done": min(to.length - 1.0, c["s_to"] + 12.0)}]
        self.state, self.reason, self.junction_id = "approach", "", c["junction"]

    # ------------------------------------------------------------------ per packet
    def update(self, t: float, pos, h: float, v: float, loc, scene: dict | None, front_m: float, autopilot: bool,
               safety_gate=None, passing_scan=None, cruise_speed_mps: float = 0.0, junction_points=None):
        """Advance along the route. Returns (seg wrapper, route lane, [stop constraints]) or None (lane follower)."""
        self.maneuver_gate = None
        self.map_pos = np.asarray(pos, dtype=float)
        self.h = float(h)
        if not self.legs or self.state in ("idle", "arrived", "rejected", "cancelled", "done"):
            return None
        if not autopilot:
            if self.kind in ("turn", "cruise") and self.state in ("approach", "gap", "turning", "following"):
                self.reset(); self.state, self.reason = "cancelled", "autopilot disengaged"
            elif self.kind == "nav":
                self.state, self.reason, self.lc, self.path_key = "standby", "autopilot not engaged", None, None
                self.passing = None
            return None
        if self.state == "standby":
            self.state, self.reason = "following", ""
        objs = self._objects(scene or {}, pos, h, v)
        self._progress(pos, h, loc)
        if self.state in ("done", "arrived") or self.k >= len(self.legs):
            return None
        leg = self.legs[self.k]
        cur = self.lane_now if self.lane_now is not None and self.seg_of[self.lane_now.id].id == leg["seg"] else None
        if cur is None and self.on_conn is None:
            cur = self.lane_by_id.get(leg["lane"])
        if self.on_conn is None and isinstance(cur, StraightLane) and self.lc is None:
            self._plan_pass(cur, leg, pos, v, objs, passing_scan, cruise_speed_mps, safety_gate)
        # lane change towards the lane this leg must end in
        if self.on_conn is None and cur is not None and cur.id != leg["lane"] and self.lc is None and self.passing is None:
            tgt = self.lane_by_id.get(leg["lane"])
            s_e = cur.local_coordinates(pos)[0]
            l_lc = float(np.clip(max(25.0, v * 3.0), 25.0, 45.0))
            room = leg["s_end"] - (s_e + 3.0 + l_lc) - (8.0 if "conn" in leg["exit"] else 0.0)
            if tgt is None or room < 0:
                self._missed(cur, leg, pos)
                leg = self.legs[self.k]
            elif self._gate_lane_change(safety_gate, cur, tgt, pos, v) or self._lane_blocked(objs, tgt, pos, v):
                self.reason = "waiting for a gap in the target lane"
            else:
                self.lc = (cur.id, tgt.id, s_e + 3.0, s_e + 3.0 + l_lc)
                self.reason = "lane change"
                self.path_key = None
        # Lane change in progress: do not revert a partially executed trajectory.
        blocked = False
        if self.lc is not None and self.on_conn is None:
            st, tg = self.lane_by_id[self.lc[0]], self.lane_by_id[self.lc[1]]
            frac = (st.local_coordinates(pos)[0] - self.lc[2]) / max(self.lc[3] - self.lc[2], 1.0)
            # Only cancel before lateral motion starts. Once committed, keep
            # the continuous trajectory and slow down rather than snap back.
            blocked = self._gate_lane_change(safety_gate, st, tg, pos, v)
            traffic = self._lane_blocked(objs, tg, pos, v, abort=True)
            abort = (frac < 0 and blocked) or (frac < (0. if self.passing is not None else .5) and traffic)
            if self.passing is not None:
                origin, _, return_at, end, _ = self.passing
                if frac < 0 and st.id == origin:
                    station = st.local_coordinates(pos)[0]
                    clear = (self._passing_lane_clear(tg, pos, passing_scan, -38., end - station)
                             and self._passing_lane_clear(st, pos, passing_scan, return_at - station - 3.,
                                                          end - station, 1.1))
                else:
                    clear = self._passing_lane_clear(tg, pos, passing_scan, -7., 12.)
                blocked = blocked or traffic or not clear
                abort = frac < 0 and blocked
            if abort:
                self.lc, self.path_key = None, None
                self.reason = "lane change aborted: traffic in the target lane"
                if self.passing is not None and st.id == self.passing[0]:
                    self.passing = None
        base = self.lane_by_id[self.lc[0]] if self.lc else cur      # a lane change is drawn from its start lane
        passing_limit = None
        if self.passing is not None and (self.lc is None or self.lc[1] == self.passing[1]):
            passing_limit = self.passing[3]
        path_leg = leg if passing_limit is None else {**leg, "s_end": passing_limit, "exit": {"end": True}}
        key = (self.k, self.on_conn["id"] if self.on_conn else None, base.id if base else None, self.lc, passing_limit)
        if self.path is None or key != self.path_key or self._near_path_end(pos):
            self.path = self._build(pos, base, path_leg)
            self.path_key = key
        if self.path is None:
            return None
        rseg, poly, meta = self.path
        s_r, lat_r = poly.local_coordinates(pos)
        if abs(lat_r) > 4.5:
            self.missed += 1
            self.state, self.reason, self.path = ("rerouting" if self.kind == "nav" else "cancelled"), "left the route", None
            return None
        done = meta["turn_done_s"] is not None and s_r > meta["turn_done_s"]
        if self.kind in ("turn", "cruise") and self.on_conn is None and cur is not None and "s_done" in leg:
            done = done or cur.local_coordinates(pos)[0] > leg["s_done"]
        if self.kind in ("turn", "cruise") and done and self.passing is None:
            self.state, self.reason, self.path = "done", "", None
            return None
        self.state = "turning" if self.on_conn is not None else ("following" if self.kind == "nav" else "approach")
        stops = self._controls(t, s_r, v, front_m, meta, objs, pos, safety_gate, junction_points)
        if passing_limit is not None:
            # Hold within reach of the verified return start if a new hazard
            # closes that gap. Budget the stop profile's stand-off in the line.
            wait_at = self.passing[2] + 2.5
            stops.append((max(0., wait_at - base.local_coordinates(pos)[0]), "overtake_return"))
        if self.lc is not None and blocked:
            # Keep following the committed path, but don't accelerate into
            # an occupied lane-change corridor.
            stops.append((max(0., v * v / 4.), "surround_lane_change"))
        return rseg, poly, stops

    def _passing_lane_clear(self, lane, pos, scan, start, end, half_width=None):
        if scan is None:
            return False
        station = lane.local_coordinates(pos)[0]
        lo, hi = station + start, station + end
        stations = np.linspace(lo, hi, math.ceil(hi - lo) + 1)
        width = lane.width / 2 + .2 if half_width is None else half_width
        # Sample across the lane as well as along it. A clear centreline is
        # insufficient when the outside edge is beyond range or occluded.
        centres = lane.start + stations[:, None] * lane.dir
        region = centres[:, None, :] + np.linspace(-width, width, 9)[None, :, None] * lane.right
        samples = world_to_ego(region.reshape(-1, 2), pos, self.h)
        if not visible_samples(scan, samples, THREE_LIDAR_RANGE_M).all():
            return False
        # Also check the actual returns so a narrow object cannot slip between
        # the visibility samples.
        _, _, points = lidar_points(scan, THREE_LIDAR_RANGE_M)
        relative = ego_to_world(points, pos, self.h) - lane.start
        along = relative @ lane.dir
        across = relative @ lane.right
        return not ((along >= lo) & (along <= hi) & (np.abs(across) <= width)).any()

    def _plan_pass(self, cur, leg, pos, v, objs, scan, speed, gate):
        station, offset = cur.local_coordinates(pos)
        if self.passing is not None:
            origin, _, return_at, limit, length = self.passing
            if cur.id == origin:
                self.passing = None
                self.reason = ""
                return
            target = self.lane_by_id[origin]
            if (station >= return_at and station + length + 3. <= limit
                    and self._passing_lane_clear(target, pos, scan, -7., length + 5., 1.1)
                    and not self._lane_blocked(objs, target, pos, v)
                    and not self._gate_lane_change(gate, cur, target, pos, v)):
                self.lc = (cur.id, origin, station + 2., station + 2. + length)
                self.reason = "returning after overtake"
            else:
                self.reason = "waiting for a gap to return" if limit - station < 25. else "overtaking"
            return
        if (scan is None or gate is None or self.kind not in ("cruise", "nav") or cur.id != leg["lane"]
                or abs(offset) > .7 or v < 2. or speed < 7.):
            return
        # At low speeds a shorter transition is feasible. Higher speeds need
        # the full three-second lane change and may not fit inside the scan.
        length = float(np.clip(v * 3., 17., 45.))
        seg = self.seg_of[cur.id]
        right = [ln for ln in seg.lanes if ln is not cur and isinstance(ln, StraightLane)
                 and ln.dir @ cur.dir > .999 and 0. < cur.local_coordinates(ln.position(station, 0.))[1] < 4.2]
        if not right:
            return
        target = min(right, key=lambda ln: cur.local_coordinates(ln.position(station, 0.))[1])
        lead = []
        for obj, point, vel in objs:
            category = obj.get("category")
            if vel is None or abs(float(vel @ cur.right)) > 1. or category not in (VEHICLE, UNCLASSIFIED):
                continue
            s, lat = cur.local_coordinates(point)
            along = float(vel @ cur.dir)
            if category == UNCLASSIFIED and ((obj.get("extent_m") or 0.) < 1.4 or along < .5):
                continue
            if 0. < s - station <= 42. and abs(lat) < cur.width / 2 and along >= -.25:
                lead.append((s - station, along))
        if not lead:
            return
        gap, lead_speed = min(lead)
        if speed - lead_speed < 2.5 or gap < 7. + max(0., v - lead_speed) * length / (2. * v):
            return
        controls = self.raw_seg[seg.id].get("controls", [])
        junction = min((q["s"] for q in controls if q["s"] >= station - 15.), default=math.inf)
        limit = min(leg["s_end"], cur.length, target.length, junction) - 14.
        passing_speed = min(v, speed)
        if passing_speed - lead_speed < 2.5:
            return
        return_at = max(length + 4., (gap + 10.) * passing_speed / (passing_speed - lead_speed))
        finish = return_at + length + 5.
        if (station + finish > limit
                or not self._passing_lane_clear(target, pos, scan, -38., finish)
                or not self._passing_lane_clear(cur, pos, scan, return_at - 3., finish, 1.1)
                or self._lane_blocked(objs, target, pos, v) or self._gate_lane_change(gate, cur, target, pos, v)):
            return
        self.passing = (cur.id, target.id, station + return_at, station + finish, length)
        self.lc = (cur.id, target.id, station + 2., station + 2. + length)
        self.reason = "overtaking"

    def _gate_lane_change(self, gate, start, target, pos, v):
        if gate is None:
            return False
        s = start.local_coordinates(pos)[0]
        h = start.heading_theta_at(s)
        delta = target.position(s, 0.) - start.position(s, 0.)
        side = "left" if delta @ np.array([-math.sin(h), math.cos(h)]) > 0 else "right"
        self.maneuver_gate = gate.check_route_maneuver("lane_change_" + side, v)
        return self.maneuver_gate.verdict != "ALLOW"

    # ------------------------------------------------------------------ progress / localisation on the route
    def _progress(self, pos, h, loc):
        if self.on_conn is not None:                       # on a junction path: done when on its exit lane
            c = self.on_conn
            to = self.lane_by_id[c["to"]]
            s, lat = to.local_coordinates(pos)
            poly = self.connector_lanes[c["id"]]
            progress, _ = poly.local_coordinates(pos)
            herr = abs(_wrap(h - to.heading_theta_at(max(0., s))))
            if (progress > poly.length - 1.0 and s >= c["s_to"] + 0.5
                    and abs(lat) < to.width / 2 + 0.3 and herr < .45):
                self.on_conn = None
                self.lane_now = to
                self.k += 1
                self.lc, self.path_key = None, None
                self.released.discard(c["junction"])
            return
        leg = self.legs[self.k]
        ln = loc[1] if loc is not None else None
        if ln is not None and self.seg_of.get(ln.id) is not None and self.seg_of[ln.id].id == leg["seg"]:
            self.lane_now = ln
            if self.lc is not None and ln.id == self.lc[1]:
                s_ln = ln.local_coordinates(pos)[0]
                if s_ln > self.lc[3] - 2.0:
                    self.lc, self.path_key = None, None
                    if self.reason == "lane change":
                        self.reason = ""
        cur = self.lane_now if self.lane_now is not None and self.seg_of[self.lane_now.id].id == leg["seg"] else None
        if cur is None:
            return
        s = cur.local_coordinates(pos)[0]
        ex = leg["exit"]
        if "conn" in ex and cur.id == leg["lane"] and s >= self.conns[ex["conn"]]["s_from"] - 0.2:
            self.on_conn = self.conns[ex["conn"]]
            self.lc = None
        elif "next" in ex and s > cur.length:
            nxt = self.legs[self.k + 1] if self.k + 1 < len(self.legs) else None
            self.k += 1
            self.lane_now = self._successor(cur, nxt)
            self.lc, self.path_key = None, None

    def _successor(self, ln, nxt_leg):
        """Lane of the next leg's segment that continues `ln` (its start is at the end of `ln`)."""
        if nxt_leg is None:
            return None
        seg = self.map.segments.get(nxt_leg["seg"])
        if seg is None:
            return self.lane_by_id.get(nxt_leg["lane"])
        end = ln.position(ln.length, 0.0)
        return min(seg.lanes, key=lambda q: float(np.hypot(*(q.position(0.0, 0.0) - end))))

    def _missed(self, cur, leg, pos):
        """The lane this leg needs cannot be reached: keep the current lane. Through lanes go straight on (the
        browser reroutes); a lane that ends at the junction takes its own junction path (same turn if possible)."""
        self.missed += 1
        ex = leg["exit"]
        want = self.conns[ex["conn"]] if "conn" in ex else None
        s_e = cur.local_coordinates(pos)[0]
        cands = [c for c in self.conns_from.get(cur.id, []) if c["s_from"] > s_e + 4.0]
        if want is not None:
            cands = [c for c in cands if c["junction"] == want["junction"]] or cands
            cands.sort(key=lambda c: (c["turn"] != want["turn"], c["s_from"]))
        else:
            cands.sort(key=lambda c: c["s_from"])
        through_end = cur.length - 1.0
        if want is not None and cands and (cands[0]["turn"] == want["turn"] or want["s_from"] + 20 > through_end):
            c = cands[0]
            to = self.lane_by_id[c["to"]]
            self.legs[self.k] = {**leg, "lane": cur.id, "s_end": c["s_from"], "exit": {"conn": c["id"]}}
            if self.kind in ("turn", "cruise") or c["to"] != want["to"]:
                self.legs[self.k + 1:] = [{"seg": self.seg_of[to.id].id, "lane": to.id,
                                           "s_end": min(to.length, c["s_to"] + 60.0), "exit": {"end": True}}]
        else:
            self.legs[self.k] = {**leg, "lane": cur.id, "s_end": min(cur.length, s_e + HORIZON_M), "exit": {"end": True}}
            self.legs[self.k + 1:] = []
        self.reason = "lane change not possible: rerouting"
        self.path_key = None

    # ------------------------------------------------------------------ route lane
    def _near_path_end(self, pos) -> bool:
        if self.path is None:
            return True
        poly, meta = self.path[1], self.path[2]
        s, _ = poly.local_coordinates(pos)
        return not meta["final"] and s > poly.length - 120.0

    def _lane_pts(self, ln, s0: float, s1: float, step: float = 1.0):
        if s1 <= s0:
            return []
        ss = np.arange(s0, s1, step).tolist() + [s1]
        return [ln.position(s, 0.0) for s in ss]

    def _build(self, pos, cur, leg):
        pts: list = []
        stops: list = []
        controls: list = []         # (route s of the line, control, junction id, turn, lane)
        meta = {"final": False, "dest_s": None, "turn_done_s": None}

        bends = meta["left_bends"] = []
        previous = self.conns.get(self.legs[self.k - 1]["exit"].get("conn")) if self.k else None

        def add_connector(c, first=False):
            nonlocal previous
            previous = c
            start = _len(pts)
            pts.extend(c["pts"].tolist()[0 if first else 1:])
            if c["turn"] == "left" or self.junctions[c["junction"]]["type"] == "roundabout":
                bends.append((start, _len(pts)))

        def add_lane(ln, s0, s1, lc=None, following=None):
            base = _len(pts)
            raw = self.raw_seg.get(self.seg_of[ln.id].id, {})
            if lc is None:
                new = self._lane_pts(ln, s0, s1)
            else:                                       # blend from ln into lc-target between lc s0..s1
                tgt = self.lane_by_id[lc[1]]
                new = []
                for s in np.arange(s0, s1, 1.0).tolist() + [s1]:
                    if s <= lc[2]:
                        w = 0.0
                    elif s >= lc[3]:
                        w = 1.0
                    else:
                        u = (s - lc[2]) / (lc[3] - lc[2]); w = u * u * (3 - 2 * u)
                    new.append(ln.position(s, 0.0) * (1 - w) + tgt.position(s, 0.0) * w)
            # Smoothstep keeps both ends tangent. Use absolute lane stations
            # so rebuilding the path part way through a turn preserves the taper.
            for conn, key, station, sign in ((previous, "exit_shift", "s_to", 1),
                                              (following, "entry_shift", "s_from", -1)):
                if not new or not conn or not conn.get(key):
                    continue
                h = ln.heading_theta_at(s0)
                right = np.array([math.sin(h), -math.cos(h)])
                for i in range(len(new)):
                    s = s1 if i == len(new) - 1 else s0 + i
                    u = 1 - sign * (s - conn[station]) / 10.
                    if 0 < u <= 1.001:
                        new[i] = new[i] + right * conn[key] * u * u * (3 - 2 * u)
            if pts and new and np.hypot(*(np.asarray(new[0]) - np.asarray(pts[-1]))) < 0.3:
                new = new[1:]
            pts.extend(new)
            for st in raw.get("stops", []):
                if s0 + 1.0 < st["s"] <= s1:
                    stops.append({**st, "s": base + st["s"] - s0})
            return base, raw

        if self.on_conn is not None:                   # on the junction path itself
            c = self.on_conn
            add_connector(c, first=True)
            to = self.lane_by_id[c["to"]]
            k_next = self.k + 1
            s_from_next = c["s_to"]
            if self.kind in ("turn", "cruise"):
                meta["turn_done_s"] = _len(pts) + 12.0
        else:
            if cur is None:
                return None
            s_e = cur.local_coordinates(pos)[0]
            s0 = max(0.0, s_e - 15.0)
            ex = leg["exit"]
            s_end = leg["s_end"]
            base, raw = add_lane(cur, s0, s_end, self.lc, self.conns.get(ex.get("conn")))
            lane_end = self.lane_by_id[self.lc[1]] if self.lc else cur
            for q in raw.get("controls", []):
                if s0 < q["s"] <= s_end + 0.5:
                    controls.append({"s": base + q["s"] - s0, "control": q["control"], "junction": q["junction"],
                                     "turn": self.conns[ex["conn"]]["turn"] if "conn" in ex and abs(q["sc"] - s_end) < 40
                                     else "straight", "lane": lane_end.id})
            if "dest" in ex:
                meta["final"], meta["dest_s"] = True, _len(pts)
                return self._wrap(pts, stops, controls, meta)
            if "end" in ex:
                meta["final"] = self.kind == "turn"
                return self._wrap(pts, stops, controls, meta)
            if "conn" in ex:
                c = self.conns[ex["conn"]]
                add_connector(c)
                if self.kind in ("turn", "cruise"):
                    meta["turn_done_s"] = _len(pts) + 12.0
                to = self.lane_by_id[c["to"]]
                s_from_next = c["s_to"]
            else:                                           # successor lane
                nxt = self.legs[self.k + 1] if self.k + 1 < len(self.legs) else None
                if nxt is None:
                    meta["final"] = True
                    return self._wrap(pts, stops, controls, meta)
                to = self._successor(lane_end, nxt)
                s_from_next = 0.0
            k_next = self.k + 1
        # following legs (arrival lane, no lane changes) up to the horizon
        k = k_next
        ln, s_from = to, s_from_next
        while k < len(self.legs) and _len(pts) < HORIZON_M + 40:
            lg = self.legs[k]
            if self.seg_of[ln.id].id != lg["seg"]:
                break
            ex = lg["exit"]
            same = ln.id == lg["lane"]
            s_end = lg["s_end"] if same or "dest" in ex else min(lg["s_end"], ln.length)
            base, raw = add_lane(ln, s_from, s_end, following=self.conns.get(ex.get("conn")) if same else None)
            for q in raw.get("controls", []):
                if s_from < q["s"] <= s_end + 0.5:
                    controls.append({"s": base + q["s"] - s_from, "control": q["control"], "junction": q["junction"],
                                     "turn": self.conns[ex["conn"]]["turn"] if "conn" in ex and same and abs(q["sc"] - s_end) < 40
                                     else "straight", "lane": ln.id})
            if "dest" in ex:
                meta["final"], meta["dest_s"] = True, _len(pts)
                break
            if "end" in ex or not same:
                meta["final"] = "end" in ex and self.kind == "turn"
                break
            if "conn" in ex:
                c = self.conns[ex["conn"]]
                add_connector(c)
                ln, s_from = self.lane_by_id[c["to"]], c["s_to"]
            else:
                if k + 1 >= len(self.legs):
                    break
                ln, s_from = self._successor(ln, self.legs[k + 1]), 0.0
            k += 1
        return self._wrap(pts, stops, controls, meta)

    def _wrap(self, pts, stops, controls, meta):
        if len(pts) < 2:
            return None
        width = 3.5
        poly = PolyLane(np.asarray(pts, dtype=float), width, f"nav_{self.route_id}_{self.k}")
        poly.left_bends = meta["left_bends"]
        meta["controls"] = controls
        rseg = RouteSegment(f"ROUTE:{self.route_id}:{self.k}", poly, stops, _NoRoadEnd())
        return rseg, poly, meta

    # ------------------------------------------------------------------ junction controls / destination
    def _controls(self, t, s_r, v, front_m, meta, objs, pos, safety_gate=None, junction_points=None):
        out = []
        self.yielding = None
        nose = s_r + front_m
        for q in meta["controls"]:
            d = q["s"] - nose
            jid, ctl = q["junction"], q["control"]
            if d < -1.0 or d > 70.0:
                continue
            j = self.junctions.get(jid)
            if j is None:
                continue
            right = q["turn"] == "right"
            # Count the mandatory standstill while waiting for traffic, even
            # when the surround or raw LiDAR gate is holding the junction.
            if ctl == "stop" and jid not in self.released:
                if d < STOP_LINE_TOL and v < 0.3:
                    self.stop_times.setdefault(jid, t)
                else:
                    self.stop_times.pop(jid, None)
            # Gate entry at the mapped line, never replace a turn trajectory
            # after entering the intersection. Signal / priority rules remain.
            if safety_gate is not None and self.on_conn is None and q["turn"] in ("left", "right") and d < max(9., v * v / 6. + 4.):
                verdict = safety_gate.check_route_maneuver("turn_" + q["turn"], v)
                if self.maneuver_gate is None or self.maneuver_gate.verdict == "ALLOW":
                    self.maneuver_gate = verdict
                if verdict.verdict != "ALLOW":
                    out.append((max(d, 0.), "surround_turn"))
                    self.yielding = "surround safety gate"
                    continue
            # A release records that the stop requirement was met. Keep
            # checking the approach until the nose is committed to the box.
            if (ctl != "roundabout" and -0.5 < d < max(10., v * v / 4. + .6 * v + 6.)
                    and self._scan_box_busy(junction_points, j)):
                out.append((max(d, 0.), "junction_busy"))
                self.yielding = "LiDAR occupancy in the junction"
                continue
            if jid in self.released:
                if d >= 0. and ctl in ("stop", "give_way") and (
                        self._priority_traffic(objs, j) or (right and self._oncoming(objs, j, q["lane"]))):
                    out.append((d, "junction_busy"))
                    self.yielding = "cross traffic after stop"
                continue
            # right of way never means driving into a junction that a crossing vehicle still occupies: before the
            # line, hold while anything crosses the box (any control type; stop / give-way also check this below)
            if ctl in ("signal", "priority") and -0.5 < d < max(10.0, v * v / 6.0 + 6.0) \
                    and self._crossing_in_box(objs, j):
                out.append((max(d, 0.0), "junction_busy")); self.yielding = "vehicle crossing the junction"
                continue
            if ctl == "signal":
                if right and d < 12.0 and self._oncoming(objs, j, q["lane"]):
                    out.append((max(d, 0.0), "turn_yield")); self.yielding = "oncoming traffic"
                continue
            if ctl == "priority":
                if right and d < 12.0 and self._oncoming(objs, j, q["lane"]):
                    out.append((max(d, 0.0), "turn_yield")); self.yielding = "oncoming traffic"
                elif d < 0.5:
                    self.released.add(jid)
                continue
            if ctl == "stop":
                stopped = t - self.stop_times.get(jid, t) >= STOP_WAIT_S
                conflict = self._box_busy(objs, j) or self._priority_traffic(objs, j) or (right and self._oncoming(objs, j, q["lane"]))
                if stopped and not conflict:
                    self.released.add(jid); self.stop_times.pop(jid, None)
                    continue
                out.append((max(d, 0.0), "stop_sign"))
                self.yielding = "stop sign" if not stopped else "cross traffic"
                continue
            if ctl == "give_way":
                conflict = self._box_busy(objs, j) or self._priority_traffic(objs, j) or (right and self._oncoming(objs, j, q["lane"]))
                if conflict:
                    out.append((max(d, 0.0), "give_way")); self.yielding = "give way: priority traffic"
                elif d < 6.0:
                    self.released.add(jid)
                continue
            if ctl == "roundabout":
                if d < 25.0 and self._ring_busy(objs, j, q):
                    out.append((max(d, 0.0), "roundabout_yield")); self.yielding = "roundabout: circulating traffic"
                elif d < 4.0:
                    self.released.add(jid)
        if meta.get("dest_s") is not None:
            d = meta["dest_s"] - nose - 1.0
            self.dest_left = max(d, 0.0)
            if d < 60.0:
                out.append((max(d, 0.0), "destination"))
                self.state = "arriving"
            if d < 3.0 and v < 0.2:
                self.state, self.reason = "arrived", "destination reached"
        else:
            self.dest_left = None
        return out

    def _objects(self, scene, pos, h, v):
        """Perceived (confirmed) objects with world position and world velocity (None if not tracked yet)."""
        out = []
        c, s = math.cos(h), math.sin(h)
        for o in scene.get("objects", []):
            if o.get("x") is None or o.get("unconfirmed"):
                continue
            w = ego_to_world(np.array([[o["x"], o["y"]]]), pos, h)[0]
            vel = None
            if o.get("rel_vx") is not None:
                rx, ry = o["rel_vx"], o["rel_vy"]
                vel = np.array([rx * c - ry * s + v * c, rx * s + ry * c + v * s])
            out.append((o, w, vel))
        return out

    def _crossing_in_box(self, objs, j, margin=1.5) -> bool:
        """A road user inside (or entering) the junction box that is not moving along the car's own direction."""
        cx, cy = j["centre"]; hx, hz = j["half"]
        u = np.array([math.cos(self.h), math.sin(self.h)])
        for o, w, vel in objs:
            if abs(w[0] - cx) > hx + margin or abs(w[1] - cy) > hz + margin:
                continue
            if vel is None:       # motion not tracked yet: only a camera-seen road user well inside the box counts
                if o.get("source") != "lidar" and abs(w[0] - cx) < hx and abs(w[1] - cy) < hz:
                    return True
                continue
            sp = float(np.hypot(*vel))
            if sp > 0.5 and abs(float(vel @ u)) / sp < 0.7:
                return True
        return False

    @staticmethod
    def _scan_box_busy(points, j):
        if points is None or not len(points):
            return False
        half = np.asarray(j["half"]) - .35
        inside = (np.abs(points - j["centre"]) < half).all(axis=1)
        return np.count_nonzero(inside) >= 2

    @staticmethod
    def _box_busy(objs, j, margin=0.5):
        cx, cy = j["centre"]; hx, hz = j["half"]
        return any(abs(w[0] - cx) < hx + margin and abs(w[1] - cy) < hz + margin for _, w, _ in objs)

    @staticmethod
    def _approaching(w, vel, centre, horizon_s, near_m, unknown_m=45.0):
        rel = np.asarray(centre) - w
        d = float(np.hypot(*rel))
        if vel is None:
            return d < unknown_m                           # motion not tracked yet (low perception rate): conservative
        sp = float(np.hypot(*vel))
        closing = float(rel @ vel) / max(d, 1e-3)
        if sp < 0.5:
            return False                                   # stationary outside the box: waiting / parked
        return closing > 0.5 and (d < near_m or d / closing < horizon_s)

    def _priority_traffic(self, objs, j):
        """Perceived vehicles on the priority road approaching the junction (within ~5 s)."""
        cx, cy = j["centre"]; hx, hz = j["half"]
        for o, w, vel in objs:
            if j["priority_axis"] == 0:
                band, along = abs(w[1] - cy) < hz + 1.0, abs(w[0] - cx)
            else:
                band, along = abs(w[0] - cx) < hx + 1.0, abs(w[1] - cy)
            if band and along < 80.0 and self._approaching(w, vel, j["centre"], 5.5, 15.0, 40.0):
                return True
        return False

    def _oncoming(self, objs, j, lane_id):
        """Right turn across the oncoming carriageway: perceived vehicles approaching from ahead (within ~6 s)."""
        ln = self.lane_by_id.get(lane_id)
        if ln is None:
            return False
        f = np.array([math.cos(ln.heading_theta_at(0.0)), math.sin(ln.heading_theta_at(0.0))])
        left = np.array([-f[1], f[0]])
        cx, cy = j["centre"]; hx, hz = j["half"]
        half_w = hz if abs(f[0]) > abs(f[1]) else hx
        for o, w, vel in objs:
            rel = w - np.array([cx, cy])
            ahead, lat = float(rel @ f), float(rel @ left)
            if abs(ahead) < max(hx, hz) + 1.0 and abs(lat) < max(hx, hz) + 1.0:
                return True                                  # in the junction box
            if ahead > 0 and ahead < 90.0 and -half_w - 1.0 < lat < 0.5 and self._approaching(w, vel, j["centre"], 7.0, 15.0, 50.0):
                return True                                  # oncoming carriageway (right of the centre line)
        return False

    def _ring_busy(self, objs, j, q):
        """Yield only to traffic occupying or approaching this actual merge.

        The island, queued vehicles behind ego and distant/downstream traffic
        do not veto the entry. Unknown motion on the merge remains conservative.
        """
        ring = j.get("ring") or {}
        R, W = ring.get("radius", 16.5), ring.get("width", 7.0)
        c = np.asarray(j["centre"], dtype=float)
        ln = self.lane_by_id.get(q["lane"])
        if ln is None:
            return False
        entry = ln.position(ln.length, 0.0)
        a0 = math.atan2(entry[1] - c[1], entry[0] - c[0])
        # The connector joins the clockwise ring about 0.5 rad downstream.
        merge_a = a0 - .5
        merge = c + R * np.array([math.cos(merge_a), math.sin(merge_a)])
        for o, w, vel in objs:
            r = float(np.linalg.norm(w - c))
            if r <= ring.get("island", 11.5) + .15:
                continue
            if not (R - W / 2 - .8 < r < R + W / 2 + 1.3):
                continue
            theta = math.atan2(w[1] - c[1], w[0] - c[0])
            da = (theta - merge_a) % (2 * math.pi)
            dist = float(np.linalg.norm(w - merge))
            if dist < 4.5:  # stationary or untracked road user at the merge
                return True
            if da > 2.0:
                continue
            tangent = np.array([math.sin(theta), -math.cos(theta)])
            if vel is None:
                if da * R < 12.:  # unresolved object close to the entry
                    return True
                continue
            approach = float(vel @ tangent)
            if approach > .5 and da * R / approach < 3.0:
                return True
        return False

    @staticmethod
    def _lane_blocked(objs, target, ego_pos, v=0.0, abort=False) -> bool:
        """Gap check for a lane change: road users in the target lane ahead must not be slower and close, and those
        behind must not be closing in. Gaps scale with the closing speed (3 s / 3.5 s); untracked motion counts as close.
        abort=True: smaller margins, used while the change is already under way."""
        s_ego, _ = target.local_coordinates(ego_pos)
        p0, p1 = target.position(max(0.0, s_ego), 0.0), target.position(max(0.0, s_ego) + 1.0, 0.0)
        u = (p1 - p0) / max(float(np.hypot(*(p1 - p0))), 1e-6)
        base = 4.0 if abort else 7.0
        for _, w, vel in objs:
            s, lat = target.local_coordinates(w)
            if abs(lat) > target.width / 2 + 0.6:
                continue
            ds = s - s_ego
            vo = None if vel is None else float(np.asarray(vel) @ u)
            if ds >= 0.0:
                need = (18.0 if not abort else 10.0) if vo is None else base + 2.0 + max(0.0, v - vo) * 3.0
                if ds < need:
                    return True
            else:
                need = (25.0 if not abort else 12.0) if vo is None else base + max(0.0, vo - v) * 3.5
                if -ds < need:
                    return True
        return False


def _len(pts) -> float:
    if len(pts) < 2:
        return 0.0
    p = np.asarray(pts, dtype=float)
    return float(np.hypot(*np.diff(p, axis=0).T).sum())
