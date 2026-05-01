import math
from collections import defaultdict
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

from .models import BeamNGRoad, Point3D


EPS = 1e-9


def dist2d(a: Point3D, b: Point3D) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def interpolate(a: Point3D, b: Point3D, t: float) -> Point3D:
    return (
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    )


def cumulative_lengths(points: List[Point3D]) -> List[float]:
    values = [0.0]
    total = 0.0

    for a, b in zip(points, points[1:]):
        total += dist2d(a, b)
        values.append(total)

    return values


def point_at_distance(points: List[Point3D], cum: List[float], distance: float) -> Point3D:
    if distance <= 0:
        return points[0]
    if distance >= cum[-1]:
        return points[-1]

    for i in range(len(cum) - 1):
        if cum[i] <= distance <= cum[i + 1]:
            seg_len = cum[i + 1] - cum[i]
            if seg_len <= EPS:
                return points[i]
            t = (distance - cum[i]) / seg_len
            return interpolate(points[i], points[i + 1], t)

    return points[-1]


def extract_subpolyline(points: List[Point3D], start_d: float, end_d: float) -> List[Point3D]:
    cum = cumulative_lengths(points)

    start = point_at_distance(points, cum, start_d)
    end = point_at_distance(points, cum, end_d)

    sub = [start]

    for p, d in zip(points[1:-1], cum[1:-1]):
        if start_d < d < end_d:
            sub.append(p)

    sub.append(end)

    cleaned = [sub[0]]
    for p in sub[1:]:
        if dist2d(cleaned[-1], p) > 0.05:
            cleaned.append(p)

    return cleaned


def segment_intersection(
    p: Point3D,
    p2: Point3D,
    q: Point3D,
    q2: Point3D,
    tolerance: float,
) -> Optional[Tuple[Point3D, Point3D, float, float]]:
    x1, y1 = p[0], p[1]
    x2, y2 = p2[0], p2[1]
    x3, y3 = q[0], q[1]
    x4, y4 = q2[0], q2[1]

    r_x = x2 - x1
    r_y = y2 - y1
    s_x = x4 - x3
    s_y = y4 - y3

    denom = r_x * s_y - r_y * s_x

    if abs(denom) < EPS:
        return None

    qmp_x = x3 - x1
    qmp_y = y3 - y1

    t = (qmp_x * s_y - qmp_y * s_x) / denom
    u = (qmp_x * r_y - qmp_y * r_x) / denom

    tol = tolerance / max(math.hypot(r_x, r_y), math.hypot(s_x, s_y), 1.0)

    if -tol <= t <= 1.0 + tol and -tol <= u <= 1.0 + tol:
        t_clamped = min(1.0, max(0.0, t))
        u_clamped = min(1.0, max(0.0, u))
        point_1 = interpolate(p, p2, t_clamped)
        point_2 = interpolate(q, q2, u_clamped)
        return point_1, point_2, t_clamped, u_clamped

    return None


def segment_angle_degrees(a: Point3D, b: Point3D, c: Point3D, d: Point3D) -> float:
    ux = b[0] - a[0]
    uy = b[1] - a[1]
    vx = d[0] - c[0]
    vy = d[1] - c[1]

    nu = math.hypot(ux, uy)
    nv = math.hypot(vx, vy)

    if nu <= EPS or nv <= EPS:
        return 0.0

    dot = abs((ux * vx + uy * vy) / (nu * nv))
    dot = max(-1.0, min(1.0, dot))
    return math.degrees(math.acos(dot))


def segment_bbox(a: Point3D, b: Point3D) -> Tuple[float, float, float, float]:
    return (
        min(a[0], b[0]),
        min(a[1], b[1]),
        max(a[0], b[0]),
        max(a[1], b[1]),
    )


def grid_cells_for_bbox(bbox: Tuple[float, float, float, float], grid_size: float) -> Iterable[Tuple[int, int]]:
    min_x, min_y, max_x, max_y = bbox
    gx0 = math.floor(min_x / grid_size)
    gy0 = math.floor(min_y / grid_size)
    gx1 = math.floor(max_x / grid_size)
    gy1 = math.floor(max_y / grid_size)

    for gx in range(gx0, gx1 + 1):
        for gy in range(gy0, gy1 + 1):
            yield gx, gy


def add_split_distance(
    split_map: Dict[int, List[float]],
    road_idx: int,
    value: float,
    total_len: float,
    endpoint_margin: float,
) -> bool:
    if value <= endpoint_margin or value >= total_len - endpoint_margin:
        return False
    split_map[road_idx].append(value)
    return True


def conservative_split_distances(
    distances: List[float],
    total_len: float,
    min_split_spacing: float,
    max_splits: int,
) -> List[float]:
    if not distances:
        return []

    values = sorted(d for d in distances if 0.0 < d < total_len)

    cleaned = []
    for d in values:
        if not cleaned or abs(d - cleaned[-1]) >= min_split_spacing:
            cleaned.append(d)

    if len(cleaned) <= max_splits:
        return cleaned

    step = len(cleaned) / max_splits
    selected = []
    for i in range(max_splits):
        selected.append(cleaned[int(i * step)])

    return selected


def split_roads_at_conservative_intersections(
    roads: List[BeamNGRoad],
    tolerance: float = 0.30,
    grid_size: float = 50.0,
    max_z_diff: float = 2.0,
    min_intersection_angle: float = 30.0,
    endpoint_margin: float = 5.0,
    min_split_spacing: float = 15.0,
    min_split_part_length: float = 20.0,
    max_splits_per_road: int = 10,
    diagnostics_path: Optional[Path] = None,
) -> Tuple[List[BeamNGRoad], dict]:
    if len(roads) < 2:
        return roads, {"enabled": True, "accepted_intersections": 0}

    road_cums = [cumulative_lengths(r.points) for r in roads]
    road_lengths = [cum[-1] for cum in road_cums]

    segments = []
    for road_idx, road in enumerate(roads):
        for seg_idx, (a, b) in enumerate(zip(road.points, road.points[1:])):
            if dist2d(a, b) <= 0.10:
                continue
            bbox = segment_bbox(a, b)
            segments.append((road_idx, seg_idx, a, b, bbox))

    grid = defaultdict(list)
    for idx, (_road_idx, _seg_idx, _a, _b, bbox) in enumerate(segments):
        for cell in grid_cells_for_bbox(bbox, grid_size):
            grid[cell].append(idx)

    candidate_pairs = set()
    for cell_segments in grid.values():
        if len(cell_segments) < 2:
            continue
        for i in range(len(cell_segments)):
            for j in range(i + 1, len(cell_segments)):
                a_idx = cell_segments[i]
                b_idx = cell_segments[j]
                if a_idx == b_idx:
                    continue
                pair = (a_idx, b_idx) if a_idx < b_idx else (b_idx, a_idx)
                candidate_pairs.add(pair)

    split_map: Dict[int, List[float]] = defaultdict(list)

    stats = {
        "enabled": True,
        "roads_before": len(roads),
        "segment_count": len(segments),
        "candidate_pairs": len(candidate_pairs),
        "raw_intersections": 0,
        "accepted_intersections": 0,
        "rejected_same_road": 0,
        "rejected_angle": 0,
        "rejected_z": 0,
        "rejected_endpoint_only": 0,
        "split_points_added": 0,
    }

    for seg_a_idx, seg_b_idx in candidate_pairs:
        r1, s1, a1, b1, _bbox1 = segments[seg_a_idx]
        r2, s2, a2, b2, _bbox2 = segments[seg_b_idx]

        if r1 == r2:
            stats["rejected_same_road"] += 1
            continue

        result = segment_intersection(a1, b1, a2, b2, tolerance=tolerance)
        if result is None:
            continue

        stats["raw_intersections"] += 1

        p1, p2, t1, t2 = result

        angle = segment_angle_degrees(a1, b1, a2, b2)
        if angle < min_intersection_angle:
            stats["rejected_angle"] += 1
            continue

        if abs(p1[2] - p2[2]) > max_z_diff:
            stats["rejected_z"] += 1
            continue

        d1 = road_cums[r1][s1] + dist2d(a1, b1) * t1
        d2 = road_cums[r2][s2] + dist2d(a2, b2) * t2

        added_1 = add_split_distance(split_map, r1, d1, road_lengths[r1], endpoint_margin)
        added_2 = add_split_distance(split_map, r2, d2, road_lengths[r2], endpoint_margin)

        if not added_1 and not added_2:
            stats["rejected_endpoint_only"] += 1
            continue

        stats["accepted_intersections"] += 1
        stats["split_points_added"] += int(added_1) + int(added_2)

    new_roads = split_roads_by_distances(
        roads=roads,
        split_map=split_map,
        min_split_spacing=min_split_spacing,
        min_split_part_length=min_split_part_length,
        max_splits_per_road=max_splits_per_road,
    )

    stats["roads_after"] = len(new_roads)

    print(f"[DEBUG] Segment candidates: {stats['segment_count']}")
    print(f"[DEBUG] Candidate segment pairs checked: {stats['candidate_pairs']}")
    print(f"[DEBUG] Raw intersections: {stats['raw_intersections']}")
    print(f"[DEBUG] Accepted intersections: {stats['accepted_intersections']}")
    print(f"[DEBUG] Split points added: {stats['split_points_added']}")
    print(f"[DEBUG] Roads before splitting: {len(roads)}")
    print(f"[DEBUG] Roads after conservative splitting: {len(new_roads)}")
    print(f"[DEBUG] Rejected by angle: {stats['rejected_angle']}")
    print(f"[DEBUG] Rejected by z-diff: {stats['rejected_z']}")
    print(f"[DEBUG] Rejected endpoint-only: {stats['rejected_endpoint_only']}")

    if diagnostics_path is not None:
        diagnostics_path.write_text(
            "\\n".join(f"{key}: {value}" for key, value in stats.items()),
            encoding="utf-8",
        )

    return new_roads, stats


def split_roads_by_distances(
    roads: List[BeamNGRoad],
    split_map: Dict[int, List[float]],
    min_split_spacing: float,
    min_split_part_length: float,
    max_splits_per_road: int,
) -> List[BeamNGRoad]:
    new_roads: List[BeamNGRoad] = []

    for road_idx, road in enumerate(roads):
        cum = cumulative_lengths(road.points)
        total_len = cum[-1]

        splits = conservative_split_distances(
            split_map.get(road_idx, []),
            total_len=total_len,
            min_split_spacing=min_split_spacing,
            max_splits=max_splits_per_road,
        )

        distances = [0.0] + splits + [total_len]
        distances = sorted(distances)

        if len(distances) <= 2:
            new_roads.append(road)
            continue

        for part_idx, (start_d, end_d) in enumerate(zip(distances, distances[1:])):
            if end_d - start_d < min_split_part_length:
                continue

            sub_points = extract_subpolyline(road.points, start_d, end_d)

            if len(sub_points) < 2:
                continue

            new_roads.append(
                BeamNGRoad(
                    road_id=f"{road.road_id}_part{part_idx}",
                    source_id=road.source_id or road.road_id,
                    road_type=road.road_type,
                    points=sub_points,
                    width=road.width,
                    material=road.material,
                    parent=road.parent,
                    length_2d=end_d - start_d,
                )
            )

    return new_roads
