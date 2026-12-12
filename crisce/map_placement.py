"""
Places a CRISCE sketch on a real BeamNG.tech map (west_coast_usa, east_coast_usa, italy).

CRISCE reconstructs the accident in a flat, metric "sketch frame" (x, y in metres, z = 0). This module searches a
map's road network for the road segment whose geometry best matches the sketch (the same junction layout, branch
angles, curvature and road width, with road under the vehicles' whole drive paths) and returns a MapPlacement that
converts between the sketch frame and the map's world frame:

    world_xy = R(theta) @ sketch_xy + t,        world_z = height of the road surface at world_xy

All of CRISCE's planning and evaluation stays in the sketch frame; the simulation converts coordinates only where
they cross to or from BeamNG (spawn points, AI scripts, debug drawings, camera, vehicle poses and bounding boxes).

The map's road network is BeamNG's navigation graph (DecalRoad centrelines with half-widths and surface heights).
Reading it requires loading the level, so it is cached as JSON per level (see loadNavgraph / fetchNavgraph).
"""
import json
import math
import os

import numpy as np
from scipy.spatial import cKDTree

MAP_LEVELS = ("west_coast_usa", "east_coast_usa", "italy")

MIN_DRIVABILITY = 0.9          # paved roads only (dirt tracks have a drivability of 0.1-0.5)
MAP_SAMPLE_SPACING_M = 1.0     # resolution of the sampled map centrelines
SKETCH_SAMPLE_SPACING_M = 1.0
JUNCTION_CLUSTER_RADIUS_M = 15.0
ARM_PROBE_DISTANCE_M = 20.0    # junction branch directions are measured this far from the junction centre
SAME_LEVEL_DZ_M = 4.0          # map points within this height of the site count as the same road level
MAX_GRADE = 0.06               # steeper drive paths are penalised (CRISCE's sketches are flat)


# ---------------------------------------------------------------------------------------------------------
# Navigation graph cache
# ---------------------------------------------------------------------------------------------------------
def navgraphCachePath(cache_dir, level):
    return os.path.join(cache_dir, "{}.json".format(level))


def loadNavgraph(cache_dir, level):
    """ Returns the cached navigation graph of a level, or None if it has not been fetched yet. """
    path = navgraphCachePath(cache_dir, level)
    if not os.path.exists(path):
        return None
    with open(path) as fp:
        return json.load(fp)


def fetchNavgraph(bng, level, cache_dir):
    """
    Loads `level` in the running simulator with an empty scenario, reads its navigation graph and caches it.
    The scenario is replaced afterwards by the actual CRISCE scenario.
    """
    from beamngpy import Scenario, Vehicle
    from beamngpy.tools.navigraph_data import NavigraphData

    scenario = Scenario(level, "crisce_navgraph_probe")
    # A scenario needs a vehicle; park it far above the map, it is never simulated
    scenario.add_vehicle(Vehicle("crisce_probe", model="etk800"), pos=(0, 0, 2000), safe_spawn=False,
                         auto_enter=False)
    scenario.make(bng)
    bng.scenario.load(scenario)
    bng.scenario.start()
    navgraph = NavigraphData(bng)
    data = {"level": level,
            "graph": navgraph.graph,
            "coords": {k: [v.x, v.y, v.z] for k, v in navgraph.coords3d.items()},
            "radius": navgraph.widths,
            "normals": {k: [v.x, v.y, v.z] for k, v in navgraph.normals.items()}}
    os.makedirs(cache_dir, exist_ok=True)
    tmp = navgraphCachePath(cache_dir, level) + ".tmp"
    with open(tmp, "w") as fp:
        json.dump(data, fp)
    os.replace(tmp, navgraphCachePath(cache_dir, level))
    bng.scenario.stop()
    return data


# ---------------------------------------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------------------------------------
def _rotation(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def _resample(polyline, spacing):
    """ Resamples an (n, k) polyline (first two columns are x, y) at a fixed arc-length spacing. """
    polyline = np.asarray(polyline, dtype=float)
    seg = np.linalg.norm(np.diff(polyline[:, :2], axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    if s[-1] < 1e-6:
        return polyline[:1].copy(), np.array([0.0])
    s_new = np.arange(0.0, s[-1] + 1e-9, spacing)
    columns = [np.interp(s_new, s, polyline[:, j]) for j in range(polyline.shape[1])]
    return np.stack(columns, axis=1), s_new


def _tangents(points):
    """ Unit tangents of a resampled polyline (central differences). """
    if len(points) < 2:
        return np.array([[1.0, 0.0]] * len(points))
    d = np.gradient(points[:, :2], axis=0)
    n = np.linalg.norm(d, axis=1, keepdims=True)
    n[n < 1e-9] = 1.0
    return d / n


def _angle(v):
    return math.atan2(v[1], v[0])


# ---------------------------------------------------------------------------------------------------------
# Map roads
# ---------------------------------------------------------------------------------------------------------
class MapRoads:
    """ The paved roads of a level as densely sampled centrelines with tangents, half-widths and normals. """

    def __init__(self, navgraph, min_drivability=MIN_DRIVABILITY):
        self.level = navgraph.get("level")
        coords = navgraph["coords"]
        radius = navgraph["radius"]
        normals = navgraph.get("normals", {})
        graph = navgraph["graph"]

        points, tangents, radii, norms, edge_ids, one_way = [], [], [], [], [], []
        self.adjacency = dict()
        seen = set()
        for a, links in graph.items():
            for b, link in links.items():
                if not isinstance(link, dict) or link.get("drivability", 1.0) < min_drivability:
                    continue
                if a not in coords or b not in coords:
                    continue
                self.adjacency.setdefault(a, set()).add(b)
                self.adjacency.setdefault(b, set()).add(a)
                key = (a, b) if a < b else (b, a)
                if key in seen:
                    continue
                seen.add(key)
                pa, pb = np.array(coords[a], float), np.array(coords[b], float)
                length = np.linalg.norm(pb[:2] - pa[:2])
                if length < 1e-3:
                    continue
                n = max(int(math.ceil(length / MAP_SAMPLE_SPACING_M)), 1)
                f = (np.arange(n) / n)[:, None]
                points.append(pa + f * (pb - pa))
                tangents.append(np.repeat(((pb[:2] - pa[:2]) / length)[None, :], n, axis=0))
                ra, rb = float(radius.get(a, 3.0)), float(radius.get(b, 3.0))
                radii.append(ra + f[:, 0] * (rb - ra))
                na = np.array(normals.get(a, (0, 0, 1)), float)
                nb = np.array(normals.get(b, (0, 0, 1)), float)
                norms.append(na + f * (nb - na))
                edge_ids.append(np.full(n, len(edge_ids)))
                one_way.append(np.full(n, bool(link.get("oneWay", False))))
        self.points = np.concatenate(points)            # (N, 3) world x, y, z
        self.tangents = np.concatenate(tangents)        # (N, 2) unit, along the edge
        self.radius = np.concatenate(radii)             # (N,) half-width (m)
        normals_arr = np.concatenate(norms)
        normals_arr /= np.maximum(np.linalg.norm(normals_arr, axis=1, keepdims=True), 1e-9)
        self.normals = normals_arr
        self.edge = np.concatenate(edge_ids)
        self.one_way = np.concatenate(one_way)
        self.tree = cKDTree(self.points[:, :2])
        self.coords = {k: np.array(v, float) for k, v in coords.items()}
        self._junctions = None

    # -----------------------------------------------------------------------------------------------------
    def junctions(self):
        """ Junctions as {'center': (x, y, z), 'arms': [unit 2D directions]}, merging nearby graph nodes. """
        if self._junctions is not None:
            return self._junctions
        nodes = [k for k, nb in self.adjacency.items() if len(nb) >= 3]
        clusters, assigned = [], set()
        for k in nodes:
            if k in assigned:
                continue
            members, queue = {k}, [k]
            while queue:
                current = queue.pop()
                for other in nodes:
                    if other in members:
                        continue
                    d = self.coords[other] - self.coords[current]
                    if np.linalg.norm(d[:2]) < JUNCTION_CLUSTER_RADIUS_M / 2 and abs(d[2]) < SAME_LEVEL_DZ_M:
                        members.add(other)
                        queue.append(other)
            assigned |= members
            clusters.append(members)

        junctions = []
        for members in clusters:
            center = np.mean([self.coords[m] for m in members], axis=0)
            arms = []
            for m in members:
                for nb in self.adjacency[m]:
                    if nb in members:
                        continue
                    probe = self._walk(m, nb, ARM_PROBE_DISTANCE_M)
                    d = probe[:2] - center[:2]
                    if np.linalg.norm(d) < 3.0:
                        continue
                    d = d / np.linalg.norm(d)
                    if all(abs(_wrap(_angle(d) - _angle(a))) > math.radians(20) for a in arms):
                        arms.append(d)
            if len(arms) >= 3:
                junctions.append({"center": center, "arms": arms})
        self._junctions = junctions
        return junctions

    def _walk(self, previous, current, distance):
        """ Follows the graph from `previous` through `current` until `distance` metres are covered. """
        travelled = np.linalg.norm(self.coords[current][:2] - self.coords[previous][:2])
        visited = {previous, current}
        while travelled < distance:
            following = [n for n in self.adjacency.get(current, ()) if n not in visited]
            if len(following) != 1:
                break
            previous, current = current, following[0]
            visited.add(current)
            travelled += np.linalg.norm(self.coords[current][:2] - self.coords[previous][:2])
        return self.coords[current]


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------------------------------------------
# Sketch geometry
# ---------------------------------------------------------------------------------------------------------
class SketchGeometry:
    """ The sketch's road centrelines, widths and the vehicles' drive paths, in the sketch frame. """

    def __init__(self, lane_nodes, drive_paths, parked_points=(), area=None):
        """
        lane_nodes: the sketch's road pieces as (x, y, z, width) polylines; drive_paths: the moving vehicles'
        paths including their run-ups; parked_points: positions of parked vehicles; area: the (x_min, x_max,
        y_min, y_max) rectangle the sketch image covers, in which the map should have no other roads.
        """
        self.lanes = [np.asarray(lane, dtype=float) for lane in lane_nodes]
        pts, tans, widths, lane_index = [], [], [], []
        for i, lane in enumerate(self.lanes):
            resampled, _ = _resample(lane, SKETCH_SAMPLE_SPACING_M)
            pts.append(resampled[:, :2])
            tans.append(_tangents(resampled))
            widths.append(resampled[:, 3] if lane.shape[1] > 3 else np.full(len(resampled), 8.0))
            lane_index.append(np.full(len(resampled), i))
        self.points = np.concatenate(pts)
        self.tangents = np.concatenate(tans)
        self.widths = np.concatenate(widths)
        self.lane_index = np.concatenate(lane_index)
        self.tree = cKDTree(self.points)
        self.total_length = len(self.points) * SKETCH_SAMPLE_SPACING_M

        # Points that must be on a road: the vehicles' whole drive paths (including the run-ups) and the
        # positions of parked vehicles
        drive = [_resample(np.asarray(p, dtype=float)[:, :2], 2.0)[0] for p in drive_paths if len(p) > 1]
        drive += [np.asarray(parked_points, dtype=float).reshape(-1, 2)] if len(parked_points) else []
        self.drive_points = np.concatenate(drive) if drive else np.zeros((0, 2))
        self.drive_paths = [np.asarray(p, dtype=float)[:, :2] for p in drive_paths if len(p) > 1]

        self.junction, self.arms = self._junctionAndArms()
        if self.junction is not None:
            self.anchor = self.junction
            self.anchor_tangent = None
        else:
            # Single road: anchor at the point of the road closest to the middle of the drive paths' crash area
            target = self.drive_points.mean(axis=0) if len(self.drive_points) else self.points.mean(axis=0)
            i = int(np.argmin(np.linalg.norm(self.points - target, axis=1)))
            self.anchor = self.points[i]
            self.anchor_tangent = self.tangents[i]
        if area is None:
            area = (self.points[:, 0].min(), self.points[:, 0].max(), self.points[:, 1].min(), self.points[:, 1].max())
        self.area = tuple(float(v) for v in area)
        corners = np.array([[area[0], area[2]], [area[0], area[3]], [area[1], area[2]], [area[1], area[3]]])
        self.extent = float(np.max(np.linalg.norm(corners - self.anchor, axis=1)))

    def _junctionAndArms(self):
        """ For sketches with several road pieces: the point where they meet and the direction of each piece. """
        if len(self.lanes) < 2:
            return None, []
        ends = []
        for i, lane in enumerate(self.lanes):
            others = np.concatenate([l[:, :2] for j, l in enumerate(self.lanes) if j != i])
            tree = cKDTree(others)
            d0 = tree.query(lane[0, :2])[0]
            d1 = tree.query(lane[-1, :2])[0]
            ends.append((lane[0, :2], lane[-1, :2]) if d0 <= d1 else (lane[-1, :2], lane[0, :2]))
        junction = np.mean([inner for inner, _ in ends], axis=0)
        arms = []
        for inner, outer in ends:
            d = outer - junction
            if np.linalg.norm(d) > 1e-6:
                arms.append(d / np.linalg.norm(d))
        return junction, arms


# ---------------------------------------------------------------------------------------------------------
# Placement
# ---------------------------------------------------------------------------------------------------------
class MapPlacement:
    """ A rigid sketch-frame -> world-frame transform on a level, with the road surface for heights. """

    def __init__(self, level, theta, translation, map_roads, site_z, score=None, details=None):
        self.level = level
        self.theta = float(theta)
        self.translation = np.asarray(translation, dtype=float)
        self.roads = map_roads
        self.site_z = float(site_z)
        self.score = score
        self.details = details or dict()
        self._R = _rotation(self.theta)

    # sketch -> world ------------------------------------------------------------------------------------
    def toWorldXY(self, xy):
        return np.asarray(xy, dtype=float)[..., :2] @ self._R.T + self.translation

    def toWorld(self, xyz, z_offset=0.0):
        """ Sketch point -> world (x, y, z) on the road surface plus `z_offset`. """
        x, y = self.toWorldXY(xyz)
        return (float(x), float(y), float(self.groundZ(x, y) + z_offset))

    def toWorldDir(self, direction):
        d = np.asarray(direction, dtype=float)
        xy = self._R @ d[:2]
        return (float(xy[0]), float(xy[1])) + ((float(d[2]),) if len(d) > 2 else ())

    # world -> sketch ------------------------------------------------------------------------------------
    def toSketch(self, xyz):
        """ World (x, y, z) -> sketch frame; z becomes the height above the road surface. """
        p = np.asarray(xyz, dtype=float)
        xy = self._R.T @ (p[:2] - self.translation)
        z = float(p[2] - self.groundZ(p[0], p[1], z_hint=p[2])) if len(p) > 2 else 0.0
        return (float(xy[0]), float(xy[1]), z)

    def toSketchDir(self, direction):
        d = np.asarray(direction, dtype=float)
        xy = self._R.T @ d[:2]
        return (float(xy[0]), float(xy[1]), float(d[2]))

    # road surface -----------------------------------------------------------------------------------------
    def _nearestRoadSamples(self, x, y, z_hint, k=12):
        dist, idx = self.roads.tree.query([x, y], k=k)
        z_ref = self.site_z if z_hint is None else z_hint
        same_level = np.abs(self.roads.points[idx, 2] - z_ref) < SAME_LEVEL_DZ_M
        if not same_level.any():
            same_level[:] = True
        return dist[same_level], idx[same_level]

    def groundZ(self, x, y, z_hint=None):
        """ Height of the matched road's surface at world (x, y) (ignores roads at other levels, e.g. bridges). """
        dist, idx = self._nearestRoadSamples(x, y, z_hint)
        dist, idx = dist[:2], idx[:2]
        if len(idx) == 1 or dist[0] < 1e-6:
            return float(self.roads.points[idx[0], 2])
        w = 1.0 / dist
        return float(np.sum(w * self.roads.points[idx, 2]) / np.sum(w))

    def roadNormal(self, x, y):
        dist, idx = self._nearestRoadSamples(x, y, None)
        return self.roads.normals[idx[0]]

    def spawnQuat(self, world_xy, world_heading):
        """
        Rotation quaternion (x, y, z, w) of a vehicle at `world_xy` facing `world_heading` (2D), with its up axis
        along the road's surface normal so that it spawns resting on sloped or banked roads. BeamNG vehicles face
        their local -Y axis with +Z up.
        """
        up = np.asarray(self.roadNormal(*world_xy), dtype=float)
        forward = np.array([world_heading[0], world_heading[1], 0.0])
        forward -= up * (forward @ up)
        forward /= np.linalg.norm(forward)
        y_axis = -forward
        x_axis = np.cross(y_axis, up)
        rotation = np.stack([x_axis, y_axis, up], axis=1)   # columns: local axes in world coordinates
        # BeamNG reads a rotation quaternion as world -> local (beamngpy.angle_to_quat((0, 0, g)) makes a
        # vehicle face (-sin g, -cos g)), i.e. the conjugate of the local -> world rotation
        x, y, z, w = _matrixToQuat(rotation)
        return (-x, -y, -z, w)

    def describe(self):
        return {"level": self.level, "rotation_deg": math.degrees(self.theta),
                "translation": self.translation.tolist(), "site_z": self.site_z,
                "score": None if self.score is None else float(self.score),
                "details": {k: float(v) for k, v in self.details.items()}}


def _matrixToQuat(m):
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return (float(x), float(y), float(z), float(w))


# ---------------------------------------------------------------------------------------------------------
# Search
# ---------------------------------------------------------------------------------------------------------
class _Scorer:
    """ Scores candidate poses (theta, translation) of a sketch on a map; lower is better. """

    def __init__(self, sketch, roads):
        self.sketch = sketch
        self.roads = roads

    def score(self, theta, t, full=True):
        sk, rd = self.sketch, self.roads
        R = _rotation(theta)
        pts = sk.points @ R.T + t
        dist, idx = rd.tree.query(pts)
        anchor_w = sk.anchor @ R.T + t
        site_z = float(np.median(rd.points[idx, 2]))

        # 1. Sketch centrelines lie on map centrelines, in the same direction (either way along the road)
        level_ok = np.abs(rd.points[idx, 2] - site_z) < SAME_LEVEL_DZ_M
        centre = np.mean(np.minimum(np.where(level_ok, dist, 15.0), 15.0))
        cos = np.abs(np.sum((sk.tangents @ R.T) * rd.tangents[idx], axis=1))
        heading = np.mean(1.0 - cos) * 10.0
        # 2. Similar road width
        width = np.mean(np.minimum(np.abs(2 * rd.radius[idx] - sk.widths), 6.0)) * 0.3

        # 3. The vehicles' drive paths (including run-ups) and parked vehicles are on the road
        off_road, grade = 0.0, 0.0
        if len(sk.drive_points):
            dp = sk.drive_points @ R.T + t
            dd, di = rd.tree.query(dp)
            outside = np.maximum(dd - rd.radius[di], 0.0)
            off_road = np.mean(np.minimum(outside, 10.0)) * 3.0 + np.mean(outside > 0.5) * 10.0
            # 4. Flat enough: the steepest grade along each drive path
            for path in sk.drive_paths:
                resampled, s = _resample(path, 5.0)
                if len(resampled) < 3:
                    continue
                pd, pi = rd.tree.query(resampled @ R.T + t)
                z = rd.points[pi, 2]
                g = np.max(np.abs(np.diff(z)) / np.maximum(np.diff(s), 1e-3))
                grade = max(grade, g)
            grade = max(grade - MAX_GRADE, 0.0) * 60.0

        if not full:
            return centre + heading + width + off_road + grade, {}

        # 5. No extra roads in the sketched area (e.g. a fourth branch, a parallel carriageway or a driveway)
        nearby = rd.tree.query_ball_point(anchor_w, sk.extent)
        extra = 0.0
        if nearby:
            nearby = np.asarray(nearby)
            nearby = nearby[np.abs(rd.points[nearby, 2] - site_z) < SAME_LEVEL_DZ_M]
            if len(nearby):
                local = (rd.points[nearby, :2] - t) @ R
                x0, x1, y0, y1 = sk.area
                inside = (local[:, 0] >= x0) & (local[:, 0] <= x1) & (local[:, 1] >= y0) & (local[:, 1] <= y1)
                local = local[inside]
            if len(nearby) and len(local):
                ds, si = sk.tree.query(local)
                unexplained = ds > sk.widths[si] / 2 + 3.0
                extra = unexplained.sum() * MAP_SAMPLE_SPACING_M / sk.total_length * 10.0
        total = centre + heading + width + off_road + grade + extra
        return total, {"centreline_offset_m": float(np.mean(dist)), "heading": heading, "width": width,
                       "off_road": off_road, "grade": grade, "extra_roads": extra, "site_z": site_z}

    def refine(self, theta, t, iterations=8):
        """ Iterative closest point in 2D: aligns the sketch centrelines with the nearest map centrelines. """
        sk, rd = self.sketch, self.roads
        for _ in range(iterations):
            R = _rotation(theta)
            pts = sk.points @ R.T + t
            dist, idx = rd.tree.query(pts)
            keep = dist < 6.0
            if keep.sum() < 10:
                break
            src, dst = sk.points[keep], rd.points[idx[keep], :2]
            # Pull along the road is unconstrained on straight roads: only use the perpendicular component
            normal = np.stack([-rd.tangents[idx[keep], 1], rd.tangents[idx[keep], 0]], axis=1)
            current = src @ R.T + t
            dst = current + normal * np.sum((dst - current) * normal, axis=1, keepdims=True)
            sc, dc = src.mean(axis=0), dst.mean(axis=0)
            H = (src - sc).T @ (dst - dc)
            new_theta = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
            new_t = dc - _rotation(new_theta) @ sc
            if abs(_wrap(new_theta - theta)) < 1e-4 and np.linalg.norm(new_t - t) < 1e-3:
                theta, t = new_theta, new_t
                break
            theta, t = new_theta, new_t
        return theta, t


def _candidates(sketch, roads):
    """ Candidate poses: sketch junction on map junctions (each arm pairing), or the sketch road along map roads. """
    poses = []
    if sketch.junction is not None:
        for junction in roads.junctions():
            if len(junction["arms"]) < len(sketch.arms):
                continue
            for a in sketch.arms:
                for b in junction["arms"]:
                    theta = _angle(b) - _angle(a)
                    t = junction["center"][:2] - _rotation(theta) @ sketch.anchor
                    poses.append((theta, t))
    else:
        step = max(int(4.0 / MAP_SAMPLE_SPACING_M), 1)
        for i in range(0, len(roads.points), step):
            tangent = roads.tangents[i]
            for sign in (1.0, -1.0):
                theta = _angle(sign * tangent) - _angle(sketch.anchor_tangent)
                t = roads.points[i, :2] - _rotation(theta) @ sketch.anchor
                poses.append((theta, t))
    return poses


def findPlacements(sketch, roads, level, count=3, min_separation=30.0, top_k=None):
    """
    Returns up to `count` MapPlacements of the sketch on a level's roads, best first, at sites at least
    `min_separation` metres apart (alternatives in case a site turns out to be unusable in the simulator).
    """
    scorer = _Scorer(sketch, roads)
    poses = _candidates(sketch, roads)
    if not poses:
        return []
    if top_k is None:
        # A single road matches long stretches of many roads equally well in the coarse pass, which ignores
        # side roads: score more of them fully
        top_k = 40 if sketch.junction is not None else 400
    # Coarse pass on every candidate, then the full score and refinement on the best ones
    coarse = sorted(((scorer.score(theta, t, full=False)[0], i) for i, (theta, t) in enumerate(poses)))
    scored = []
    for _, i in coarse[:top_k]:
        theta, t = scorer.refine(*poses[i])
        total, details = scorer.score(theta, t, full=True)
        scored.append((total, theta, t, details))
    scored.sort(key=lambda entry: entry[0])
    placements, sites = [], []
    for total, theta, t, details in scored:
        site = sketch.anchor @ _rotation(theta).T + t
        if any(np.linalg.norm(site - other) < min_separation for other in sites):
            continue
        sites.append(site)
        placements.append(MapPlacement(level, theta, t, roads, details["site_z"], score=float(total),
                                       details=details))
        if len(placements) == count:
            break
    return placements


def findPlacement(sketch, roads, level, top_k=None):
    """ Returns the best MapPlacement of the sketch on a level's roads, or None. """
    placements = findPlacements(sketch, roads, level, count=1, top_k=top_k)
    return placements[0] if placements else None


def placeSketch(sketch, navgraphs):
    """ Finds the best placement over several levels ({level: navgraph}); returns (best, {level: placement}). """
    results = dict()
    for level, navgraph in navgraphs.items():
        results[level] = findPlacement(sketch, MapRoads(navgraph), level)
    candidates = [p for p in results.values() if p is not None]
    if not candidates:
        raise RuntimeError("no road on {} matches the sketch".format(", ".join(navgraphs)))
    return min(candidates, key=lambda p: p.score), results
