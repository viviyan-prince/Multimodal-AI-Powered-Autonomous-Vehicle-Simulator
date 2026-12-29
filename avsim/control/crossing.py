"""Short-range crossing prediction from consecutive raw LiDAR scans and ego poses."""
from collections import deque
import math

import numpy as np

from avsim.fusion.lidar import lidar_points
from avsim.fusion.path import point_to_path


class CrossingMonitor:
    """Keep compact returns in view across the camera edge and road boundary.

    Compare positions in the world frame so turning the car does not create
    apparent lateral motion. Only the last half-second of scans is retained.
    """

    def __init__(self):
        self.history = deque(maxlen=32)

    def reset(self):
        self.history.clear()

    @staticmethod
    def _centres(cloud):
        # Split at angular or depth discontinuities, joining the seam at ray zero.
        idx, ranges, pts = lidar_points(cloud)
        if len(idx) < 3:
            return []
        cuts = np.flatnonzero((np.diff(idx) > 1) | (np.abs(np.diff(ranges)) > .45)) + 1
        groups = np.split(pts, cuts)
        if len(groups) > 1 and idx[0] == 0 and idx[-1] == len(cloud) - 1 and abs(ranges[0] - ranges[-1]) < .45:
            groups[0] = np.vstack((groups.pop(), groups[0]))
        centres = []
        for group in groups:
            if len(group) < 3 or np.min(np.abs(group[:, 0])) > 18:
                continue
            lo, hi = group.min(axis=0), group.max(axis=0)
            size = max(hi - lo)
            if not .25 <= size <= 5.5:
                continue
            centre = (lo + hi) * .5
            if abs(centre[1]) < (25 if size > 1.15 else 10):
                centres.append((centre, size, lo[0]))
        return centres

    def update(self, cloud, pos, heading, speed, path, t, stop_at=None):
        """Return the nearest crossing distance along the path from the bumper."""
        if self.history and t < self.history[-1][0]:
            self.reset()
        while self.history and t - self.history[0][0] > .5:
            self.history.popleft()
        co, si = math.cos(heading), math.sin(heading)
        rot = np.array([[co, si], [-si, co]])
        points = self._centres(cloud)
        world = np.asarray([p[0] for p in points]).reshape(-1, 2) @ rot + pos
        self.history.append((t, world))
        if not points:
            return None
        # Choose a long enough baseline for the velocity estimate to reject range noise.
        prior = next(((t - stamp, old) for stamp, old in reversed(self.history)
                      if t - stamp >= .24 and len(old)), None)
        if prior is None:
            return None
        dt, prev = prior
        nearest = None
        for (pt, size, front), xy in zip(points, world):
            if pt[0] < 0:
                continue
            delta = xy - prev
            distances = np.hypot(delta[:, 0], delta[:, 1])
            i = distances.argmin()
            large = size > 1.15
            if not .4 * dt < distances[i] < (16. if large else 2.6) * dt:
                continue
            velocity = delta[i] @ rot.T / dt
            s, lateral = point_to_path(path, pt)
            # Do not queue across a walking line. A pedestrian can reach
            # the side of a car during a long red light even with no TTC risk.
            blocking = stop_at is not None and abs(s - stop_at) < 3.6 and s > 2.5
            lat_lim = 24 if large else (9 if blocking else 6)
            if s <= 0 or abs(lateral) > lat_lim:
                continue
            _, future = point_to_path(path, pt + velocity * .5)
            toward = (lateral - future) * math.copysign(2., lateral)
            if abs(toward) < .45:
                continue
            gap = max(0., s - 2.12 - .4)
            # Include the rear of the vehicle in the time needed to clear the crossing.
            # At a standstill consider a possible restart instead of dividing by zero.
            arrival = gap / max(speed, 3.)
            departure = (s + 2.52) / max(speed, 3.)
            if large:
                # Fast perpendicular crossing vehicle (e.g. unsignalised junction cross-traffic).
                if abs(lateral) > 2.5 and toward > 4.0 and s < 16.0:
                    enter = (abs(lateral) - 2.1) / toward
                    leave = (abs(lateral) + 2.1) / toward
                    if enter <= min(3.5, departure + .8) and leave >= arrival - .6:
                        gap = max(0., s - 2.12 - .5)
                        conflict = True
                    else:
                        continue
                else:
                    # A slow adjacent vehicle cutting in. Use the nearest visible
                    # surface for braking, not the centre of the visible side.
                    if (abs(lateral) >= 10 or distances[i] >= 5. * dt or
                            front < 4. or not 1.4 < size < 2.45 or abs(pt[1] - lateral) > .35 or
                            not .85 < toward < 2.6 or not 1.9 < abs(lateral) < 3.4 or speed < 4. or
                            (abs(lateral) - 1.95) / toward > departure + .4):
                        continue
                    gap = max(0., s - (pt[0] - front) - 2.12)
                    conflict = True
            elif blocking:
                conflict = True
            elif toward > 0:
                enter = (abs(lateral) - 1.45) / toward
                leave = (abs(lateral) + 1.45) / toward
                conflict = enter <= min(4., departure + .7) and leave >= arrival - .5
            else:
                # Allow a walker to clear before restarting from a near stop.
                conflict = speed < 2. and s < 12 and abs(lateral) < 4.2
            # Once alongside, don't turn a safe pass into a side impact
            # by stopping next to a distant walker. In-path AEB still applies.
            if gap < .2 and abs(lateral) > 2.3 and speed > 1.5:
                continue
            if conflict and (nearest is None or gap < nearest):
                nearest = gap
        return nearest
