"""Geometry shared by scene tests and the grader."""
from collections import deque
from math import atan2, cos, degrees, pi, radians, sin
import random

import numpy as np

ROBOT_LENGTH = 0.61
ROBOT_WIDTH = 0.56
CUBE_SIZE = 0.20
DEFAULT_FRONT_CLEARANCE = 0.20
VISION_START_XY = (0.0, 0.0)


def wrap(angle):
    return (angle + pi) % (2 * pi) - pi


def symmetric_yaw_error(estimate, truth):
    return abs((estimate - truth + pi / 4) % (pi / 2) - pi / 4)


def front_face_normal(cube_pose, approach_from=VISION_START_XY):
    """Outward normal angle (rad) of the cube face most facing approach_from."""
    if len(cube_pose) == 4:
        cx, cy, _, yaw_deg = cube_pose
        yaw = radians(yaw_deg)
    else:
        cx, cy, yaw = cube_pose[:3]
    toward = atan2(approach_from[1] - cy, approach_from[0] - cx)
    normals = [wrap(yaw + k * pi / 2) for k in range(4)]
    return min(normals, key=lambda n: abs(wrap(n - toward)))


def second_goal(cube_pose, offset=(DEFAULT_FRONT_CLEARANCE, 0.0), approach_from=VISION_START_XY,
                robot_half_length=ROBOT_LENGTH / 2, cube_half_size=CUBE_SIZE / 2):
    """Face-aligned docking pose (x, y, yaw) in map frame.

    offset=(front_clearance_m, lateral_m): defaults to 0.20 m front-bumper-to-cube-face
    clearance (0.605 m center-to-center standoff) and 0.0 m lateral shift, with robot
    heading strictly perpendicular into the selected cube face.
    """
    cx, cy = cube_pose[0], cube_pose[1]
    normal = front_face_normal(cube_pose, approach_from=approach_from)
    clearance_m = DEFAULT_FRONT_CLEARANCE if offset is None else float(offset[0])
    lateral_m = 0.0 if offset is None or len(offset) < 2 else float(offset[1])
    standoff = robot_half_length + cube_half_size + clearance_m
    tx = cx + standoff * cos(normal) - lateral_m * sin(normal)
    ty = cy + standoff * sin(normal) + lateral_m * cos(normal)
    return tx, ty, wrap(normal + pi)


def default_cube_pose(spec, track):
    """Return the fixed reference cube pose [x, y, z, yaw_deg] for the given track."""
    cube = spec['cube']
    if track == 'lidar' and 'lidar_default_pose' in cube:
        return list(cube['lidar_default_pose'])
    return list(cube['cases']['default']['pose'])


def sample_cube_pose(spec, track, seed=None, avoid_tie_deg=6.0):
    """Sample a random red-cube pose [x, y, z, yaw_deg] inside the track's spawn zone.

    For vision track, rejects orientations within `avoid_tie_deg` of a 45-deg corner
    tie relative to vision_start so the nearest front face is always unambiguous.
    """
    zone = spec['cube']['spawn_zones'][track]
    rng = seed if isinstance(seed, random.Random) else random.Random(seed)
    x = rng.uniform(float(zone['x'][0]), float(zone['x'][1]))
    y = rng.uniform(float(zone['y'][0]), float(zone['y'][1]))
    z = float(zone.get('z', 0.10))
    lo, hi = float(zone['yaw_deg'][0]), float(zone['yaw_deg'][1])
    start_xy = tuple(spec['vision_start'][:2]) if track == 'vision' else tuple(spec['lidar_start'][:2])
    toward = atan2(start_xy[1] - y, start_xy[0] - x)
    yaw_deg = rng.uniform(lo, hi)
    if track == 'vision' and avoid_tie_deg > 0:
        for _ in range(64):
            cand = rng.uniform(lo, hi)
            normal = front_face_normal((x, y, z, cand), approach_from=start_xy)
            if abs(degrees(wrap(normal - toward))) <= 45.0 - avoid_tie_deg:
                yaw_deg = cand
                break
    return [round(x, 4), round(y, 4), round(z, 4), round(yaw_deg, 2)]


def rotation(yaw):
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s], [s, c]])


def rectangle(x, y, length, width, yaw=0.0):
    return np.array([[-length, -width], [length, -width], [length, width],
                     [-length, width]]) @ rotation(yaw).T / 2 + (x, y)


def clearance(a, b):
    """Exact exterior distance, or nonpositive signed separation on contact."""
    edges = np.concatenate((np.roll(a, -1, axis=0) - a, np.roll(b, -1, axis=0) - b))
    normals = edges @ rotation(pi / 2).T / np.linalg.norm(edges, axis=1)[:, None]
    ap, bp = a @ normals.T, b @ normals.T
    separation = np.maximum(ap.min(axis=0) - bp.max(axis=0), bp.min(axis=0) - ap.max(axis=0)).max()
    if separation <= 0:
        return float(separation)

    def vertex_edge(vertices, polygon):
        edge = np.roll(polygon, -1, axis=0) - polygon
        delta = vertices[:, None, :] - polygon
        fraction = np.clip(np.sum(delta * edge, axis=2) / np.sum(edge * edge, axis=1), 0, 1)
        return float(np.linalg.norm(delta - fraction[:, :, None] * edge, axis=2).min())

    return min(vertex_edge(a, b), vertex_edge(b, a))


def wall_polygons(spec, track='lidar'):
    walls = spec['vision_arena']['walls'] if track == 'vision' else spec['walls']
    return [rectangle(*wall['pose'][:2], *wall['size'][:2]) for wall in walls.values()]


def robot_clearance(pose, walls):
    x, y, yaw = pose
    footprint = rectangle(x, y, 0.61, 0.56, yaw)
    return min(clearance(footprint, wall) for wall in walls)


def cell_graph(spec):
    grid = spec['grid']
    step = grid['step']
    walls = wall_polygons(spec)
    graph = {(c, r): [] for c in range(grid['columns']) for r in range(grid['rows'])}
    for c, r in graph:
        for dc, dr in ((1, 0), (0, 1)):
            neighbor = c + dc, r + dr
            if neighbor not in graph:
                continue
            crossing = rectangle((c + dc / 2) * step, (r + dr / 2) * step,
                                 0.02, 0.02)
            if all(clearance(crossing, wall) > 0 for wall in walls):
                graph[c, r].append(neighbor)
                graph[neighbor].append((c, r))
    return graph


def shortest_path(graph, start, goal):
    queue = deque([[start]])
    seen = {start}
    while queue:
        path = queue.popleft()
        if path[-1] == goal:
            return path
        for neighbor in graph[path[-1]]:
            if neighbor not in seen:
                queue.append([*path, neighbor])
                seen.add(neighbor)
    return []


def quaternion_yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
