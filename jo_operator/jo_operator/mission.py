"""Mission files and corridor geometry (pure Python, no ROS imports).

A mission YAML uses the same format as jo_navigation/missions/*.yaml:

    points:
      a: {lat: 43.68, lon: 10.48}
      b: {lat: 43.69, lon: 10.49}
    mission: [a, b]          # the work corridor, in driving order
    exit: [b, parking]       # OPTIONAL: path from the end of work to parking
    description: "..."       # OPTIONAL: shown in the app

The corridor is a polyline in the map frame. Progress along it is measured
by the arc length `s`, in metres from the first waypoint.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

import yaml


@dataclass
class GeoPoint:
    label: str
    lat: float
    lon: float
    alt: float = 0.0


@dataclass
class MissionFile:
    name: str
    corridor: List[GeoPoint]
    exit: List[GeoPoint] = field(default_factory=list)
    description: str = ''


def _resolve(points: dict, labels: Sequence[str], section: str) -> List[GeoPoint]:
    out = []
    for label in labels or []:
        if label not in points:
            raise ValueError(f"'{section}' references '{label}', which is not defined in 'points'")
        p = points[label] or {}
        if 'lat' not in p or 'lon' not in p:
            raise ValueError(f"Point '{label}' must have 'lat' and 'lon'")
        out.append(GeoPoint(str(label), float(p['lat']), float(p['lon']), float(p.get('alt', 0.0))))
    return out


def load_mission_file(path: str) -> MissionFile:
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    if 'points' not in data or 'mission' not in data:
        raise ValueError("The mission YAML must contain the 'points' and 'mission' sections")
    corridor = _resolve(data['points'], data['mission'], 'mission')
    if len(corridor) < 2:
        raise ValueError('The corridor needs at least 2 waypoints')
    return MissionFile(
        name=os.path.splitext(os.path.basename(path))[0],
        corridor=corridor,
        exit=_resolve(data['points'], data.get('exit') or [], 'exit'),
        description=str(data.get('description', '')),
    )


def list_mission_files(directory: str) -> List[str]:
    if not directory or not os.path.isdir(directory):
        return []
    return sorted(
        os.path.splitext(f)[0]
        for f in os.listdir(directory)
        if f.endswith(('.yaml', '.yml'))
    )


@dataclass
class Vertex:
    x: float
    y: float
    lat: float
    lon: float


Pose2D = Tuple[float, float, float]  # x, y, yaw


class Corridor:
    """A map-frame polyline that also stores the lat/lon of each vertex.

    Consecutive duplicate points are removed. The class answers three
    questions: where along the corridor the robot is (`project`), the pose at
    a given arc length (`pose_at`), and the list of poses between two arc
    lengths (`slice`).
    """

    def __init__(self, vertices: Sequence[Vertex]):
        clean: List[Vertex] = []
        for v in vertices:
            if not clean or math.hypot(v.x - clean[-1].x, v.y - clean[-1].y) > 0.05:
                clean.append(v)
        if len(clean) < 2:
            raise ValueError('The corridor is degenerate: fewer than 2 distinct points')
        self.vertices = clean
        self.cum = [0.0]
        for a, b in zip(clean, clean[1:]):
            self.cum.append(self.cum[-1] + math.hypot(b.x - a.x, b.y - a.y))

    @property
    def length(self) -> float:
        return self.cum[-1]

    def _segment_at(self, s: float) -> Tuple[int, float]:
        s = min(max(s, 0.0), self.length)
        for i in range(len(self.vertices) - 1):
            if s <= self.cum[i + 1] or i == len(self.vertices) - 2:
                seg = self.cum[i + 1] - self.cum[i]
                t = 0.0 if seg <= 0 else (s - self.cum[i]) / seg
                return i, min(max(t, 0.0), 1.0)
        return len(self.vertices) - 2, 1.0

    def pose_at(self, s: float) -> Pose2D:
        i, t = self._segment_at(s)
        a, b = self.vertices[i], self.vertices[i + 1]
        return (a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), math.atan2(b.y - a.y, b.x - a.x))

    def latlon_at(self, s: float) -> Tuple[float, float]:
        i, t = self._segment_at(s)
        a, b = self.vertices[i], self.vertices[i + 1]
        return (a.lat + t * (b.lat - a.lat), a.lon + t * (b.lon - a.lon))

    def project(self, x: float, y: float, s_hint: Optional[float] = None,
                window: float = 30.0) -> Tuple[float, float]:
        """Return (s, cross_track_distance) of the closest corridor point.

        When `s_hint` is given, the search is limited to segments within
        +/- `window` metres of it. This keeps a corridor that doubles back
        on itself from making the progress value jump.
        """
        best = (0.0, float('inf'))
        for i, (a, b) in enumerate(zip(self.vertices, self.vertices[1:])):
            seg = self.cum[i + 1] - self.cum[i]
            lo, hi = 0.0, 1.0  # allowed range of t on this segment
            if s_hint is not None:
                lo = max(0.0, (s_hint - window - self.cum[i]) / seg)
                hi = min(1.0, (s_hint + window - self.cum[i]) / seg)
                if lo > hi:
                    continue
            dx, dy = b.x - a.x, b.y - a.y
            t = ((x - a.x) * dx + (y - a.y) * dy) / (seg * seg)
            t = max(lo, min(hi, t))
            px, py = a.x + t * dx, a.y + t * dy
            d = math.hypot(x - px, y - py)
            if d < best[1]:
                best = (self.cum[i] + t * seg, d)
        if best[1] == float('inf') and s_hint is not None:
            return self.project(x, y, None)
        return best

    def slice(self, s0: float, s1: float, spacing: float = 2.0) -> List[Pose2D]:
        """Poses from s0 (exclusive) to s1 (inclusive), about `spacing` m apart.

        The corridor vertices that fall in the range are always included, so
        corners are kept.
        """
        s0, s1 = max(0.0, s0), min(self.length, s1)
        if s1 <= s0:
            return []
        stations = set()
        n = max(1, int(math.ceil((s1 - s0) / spacing)))
        for k in range(1, n + 1):
            stations.add(round(s0 + (s1 - s0) * k / n, 3))
        for c in self.cum:
            if s0 + 0.5 < c < s1 - 0.5:
                stations.add(round(c, 3))
        return [self.pose_at(s) for s in sorted(stations)]

    def latlon_polyline(self) -> List[Tuple[float, float]]:
        return [(v.lat, v.lon) for v in self.vertices]


def build_corridor(points: Sequence[GeoPoint],
                   to_map: Callable[[GeoPoint], Tuple[float, float]]) -> Corridor:
    """Convert GeoPoints to a map-frame Corridor with a lat/lon -> (x, y) function."""
    verts = []
    for p in points:
        x, y = to_map(p)
        verts.append(Vertex(x, y, p.lat, p.lon))
    return Corridor(verts)


def local_enu(origin_lat: float, origin_lon: float) -> Callable[[GeoPoint], Tuple[float, float]]:
    """Equirectangular approximation, used by the simulator and in tests only."""
    r = 6378137.0
    k = math.cos(math.radians(origin_lat))

    def f(p: GeoPoint) -> Tuple[float, float]:
        return (math.radians(p.lon - origin_lon) * r * k, math.radians(p.lat - origin_lat) * r)
    return f
