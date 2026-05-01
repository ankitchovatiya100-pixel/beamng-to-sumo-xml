
import csv
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .models import BeamNGRoad, Point3D
from .geometry_processing import (
    cumulative_lengths,
    dist2d,
    segment_bbox,
    grid_cells_for_bbox,
    split_roads_by_distances,
)


def closest_point_on_segment(p: Point3D, a: Point3D, b: Point3D) -> Tuple[Point3D, float, float]:
    ax, ay = a[0], a[1]
    bx, by = b[0], b[1]
    px, py = p[0], p[1]

    vx = bx - ax
    vy = by - ay
    length_sq = vx * vx + vy * vy

    if length_sq <= 1e-9:
        return a, 0.0, dist2d(p, a)

    t = ((px - ax) * vx + (py - ay) * vy) / length_sq
    t = max(0.0, min(1.0, t))

    q = (
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    )

    return q, t, dist2d(p, q)


def endpoint_records(roads: List[BeamNGRoad]) -> List[Tuple[int, str, Point3D]]:
    records = []
    for idx, road in enumerate(roads):
        records.append((idx, "start", road.points[0]))
        records.append((idx, "end", road.points[-1]))
    return records


def _endpoint_pair_key(a: Tuple[int, str], b: Tuple[int, str]) -> Tuple[Tuple[int, str], Tuple[int, str]]:
    return tuple(sorted([a, b]))  # type: ignore


def find_nearest_endpoint_candidate(
    endpoint: Point3D,
    own_road_idx: int,
    endpoint_kind: str,
    endpoints: List[Tuple[int, str, Point3D]],
    max_bridge_distance: float,
    max_z_diff: float,
    min_bridge_length: float,
    used_endpoint_pairs: set,
) -> Optional[dict]:
    best = None

    own_key = (own_road_idx, endpoint_kind)

    for other_idx, other_kind, other_point in endpoints:
        if other_idx == own_road_idx:
            continue

        pair_key = _endpoint_pair_key(own_key, (other_idx, other_kind))
        if pair_key in used_endpoint_pairs:
            continue

        distance = dist2d(endpoint, other_point)

        if distance > max_bridge_distance:
            continue

        if distance < min_bridge_length:
            continue

        if abs(endpoint[2] - other_point[2]) > max_z_diff:
            continue

        if best is None or distance < best["distance"]:
            best = {
                "type": "endpoint",
                "distance": distance,
                "target_road_idx": other_idx,
                "target_endpoint": other_kind,
                "target_point": other_point,
                "pair_key": pair_key,
            }

    return best


def find_nearest_segment_candidate(
    endpoint: Point3D,
    own_road_idx: int,
    roads: List[BeamNGRoad],
    road_cums: List[List[float]],
    road_lengths: List[float],
    segments: list,
    grid: dict,
    max_bridge_distance: float,
    max_z_diff: float,
    projection_margin: float,
    min_bridge_length: float,
    grid_size: float,
) -> Optional[dict]:
    search_radius = max_bridge_distance

    min_x = endpoint[0] - search_radius
    min_y = endpoint[1] - search_radius
    max_x = endpoint[0] + search_radius
    max_y = endpoint[1] + search_radius

    candidate_segment_indices = set()
    for cell in grid_cells_for_bbox((min_x, min_y, max_x, max_y), grid_size):
        candidate_segment_indices.update(grid.get(cell, []))

    best = None
    checked = 0
    rejected_z = 0
    rejected_margin = 0
    rejected_short = 0

    for seg_global_idx in candidate_segment_indices:
        target_road_idx, target_seg_idx, a, b, _bbox = segments[seg_global_idx]

        if target_road_idx == own_road_idx:
            continue

        if roads[target_road_idx].source_id and roads[target_road_idx].source_id == roads[own_road_idx].source_id:
            continue

        q, t, distance = closest_point_on_segment(endpoint, a, b)
        checked += 1

        if distance > max_bridge_distance:
            continue

        if abs(endpoint[2] - q[2]) > max_z_diff:
            rejected_z += 1
            continue

        target_distance = road_cums[target_road_idx][target_seg_idx] + dist2d(a, b) * t
        target_total = road_lengths[target_road_idx]

        if target_distance <= projection_margin or target_distance >= target_total - projection_margin:
            rejected_margin += 1
            continue

        if distance < min_bridge_length:
            rejected_short += 1
            continue

        if best is None or distance < best["distance"]:
            best = {
                "type": "segment",
                "distance": distance,
                "target_road_idx": target_road_idx,
                "target_seg_idx": target_seg_idx,
                "target_point": q,
                "target_distance": target_distance,
            }

    if best is not None:
        best["checked"] = checked
        best["rejected_z"] = rejected_z
        best["rejected_margin"] = rejected_margin
        best["rejected_short"] = rejected_short

    return best


def bridge_endpoint_gaps(
    roads: List[BeamNGRoad],
    max_bridge_distance: float = 8.0,
    max_z_diff: float = 3.0,
    projection_margin: float = 5.0,
    min_bridge_length: float = 1.0,
    max_total_bridges: int = 2000,
    grid_size: float = 50.0,
    diagnostics_csv_path: Optional[Path] = None,
    summary_path: Optional[Path] = None,
) -> Tuple[List[BeamNGRoad], dict]:
    if len(roads) < 2:
        return roads, {"enabled": True, "bridges_created": 0}

    road_cums = [cumulative_lengths(r.points) for r in roads]
    road_lengths = [cum[-1] for cum in road_cums]

    segments = []
    for road_idx, road in enumerate(roads):
        for seg_idx, (a, b) in enumerate(zip(road.points, road.points[1:])):
            if dist2d(a, b) < 0.25:
                continue
            bbox = segment_bbox(a, b)
            segments.append((road_idx, seg_idx, a, b, bbox))

    grid = defaultdict(list)
    for seg_global_idx, (_road_idx, _seg_idx, _a, _b, bbox) in enumerate(segments):
        for cell in grid_cells_for_bbox(bbox, grid_size):
            grid[cell].append(seg_global_idx)

    endpoints = endpoint_records(roads)

    split_map: Dict[int, List[float]] = defaultdict(list)
    connectors: List[BeamNGRoad] = []
    diagnostics_rows = []
    used_endpoint_pairs = set()

    stats = {
        "enabled": True,
        "roads_before": len(roads),
        "endpoints_checked": len(endpoints),
        "candidate_segments_checked": 0,
        "endpoint_bridges_created": 0,
        "segment_bridges_created": 0,
        "rejected_no_candidate": 0,
        "rejected_z": 0,
        "rejected_projection_margin": 0,
        "rejected_too_short": 0,
        "bridges_created": 0,
    }

    for road_idx, endpoint_kind, endpoint in endpoints:
        if stats["bridges_created"] >= max_total_bridges:
            break

        endpoint_candidate = find_nearest_endpoint_candidate(
            endpoint=endpoint,
            own_road_idx=road_idx,
            endpoint_kind=endpoint_kind,
            endpoints=endpoints,
            max_bridge_distance=max_bridge_distance,
            max_z_diff=max_z_diff,
            min_bridge_length=min_bridge_length,
            used_endpoint_pairs=used_endpoint_pairs,
        )

        segment_candidate = find_nearest_segment_candidate(
            endpoint=endpoint,
            own_road_idx=road_idx,
            roads=roads,
            road_cums=road_cums,
            road_lengths=road_lengths,
            segments=segments,
            grid=grid,
            max_bridge_distance=max_bridge_distance,
            max_z_diff=max_z_diff,
            projection_margin=projection_margin,
            min_bridge_length=min_bridge_length,
            grid_size=grid_size,
        )

        if segment_candidate is not None:
            stats["candidate_segments_checked"] += segment_candidate.get("checked", 0)
            stats["rejected_z"] += segment_candidate.get("rejected_z", 0)
            stats["rejected_projection_margin"] += segment_candidate.get("rejected_margin", 0)
            stats["rejected_too_short"] += segment_candidate.get("rejected_short", 0)

        best = None
        if endpoint_candidate is not None and segment_candidate is not None:
            best = endpoint_candidate if endpoint_candidate["distance"] <= segment_candidate["distance"] else segment_candidate
        elif endpoint_candidate is not None:
            best = endpoint_candidate
        elif segment_candidate is not None:
            best = segment_candidate

        if best is None:
            stats["rejected_no_candidate"] += 1
            continue

        target_road_idx = best["target_road_idx"]
        target_point = best["target_point"]

        if best["type"] == "segment":
            split_map[target_road_idx].append(best["target_distance"])
            stats["segment_bridges_created"] += 1
        else:
            used_endpoint_pairs.add(best["pair_key"])
            stats["endpoint_bridges_created"] += 1

        bridge_id = f"bridge_{len(connectors)}_{roads[road_idx].road_id}_{endpoint_kind}_to_{roads[target_road_idx].road_id}"
        bridge_width = roads[road_idx].width or roads[target_road_idx].width

        connectors.append(
            BeamNGRoad(
                road_id=bridge_id,
                source_id=bridge_id,
                road_type="GapBridge",
                points=[endpoint, target_point],
                width=bridge_width,
                material="gap_bridge",
                parent="generated",
                length_2d=best["distance"],
            )
        )

        stats["bridges_created"] += 1

        diagnostics_rows.append(
            {
                "bridge_id": bridge_id,
                "bridge_type": best["type"],
                "source_road": roads[road_idx].road_id,
                "endpoint": endpoint_kind,
                "target_road": roads[target_road_idx].road_id,
                "distance": f"{best['distance']:.3f}",
                "endpoint_x": f"{endpoint[0]:.3f}",
                "endpoint_y": f"{endpoint[1]:.3f}",
                "target_x": f"{target_point[0]:.3f}",
                "target_y": f"{target_point[1]:.3f}",
                "z_diff": f"{abs(endpoint[2] - target_point[2]):.3f}",
            }
        )

    split_roads = split_roads_by_distances(
        roads=roads,
        split_map=split_map,
        min_split_spacing=3.0,
        min_split_part_length=5.0,
        max_splits_per_road=50,
    )

    result_roads = split_roads + connectors

    stats["roads_after_target_splitting"] = len(split_roads)
    stats["roads_after_adding_bridges"] = len(result_roads)

    print(f"[DEBUG] Gap endpoints checked: {stats['endpoints_checked']}")
    print(f"[DEBUG] Gap bridges created: {stats['bridges_created']}")
    print(f"[DEBUG] Endpoint bridges: {stats['endpoint_bridges_created']}")
    print(f"[DEBUG] Segment bridges: {stats['segment_bridges_created']}")
    print(f"[DEBUG] Roads after bridge target splitting: {stats['roads_after_target_splitting']}")
    print(f"[DEBUG] Roads after adding bridge connectors: {stats['roads_after_adding_bridges']}")

    if diagnostics_csv_path is not None:
        diagnostics_csv_path.parent.mkdir(parents=True, exist_ok=True)
        with diagnostics_csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "bridge_id",
                    "bridge_type",
                    "source_road",
                    "endpoint",
                    "target_road",
                    "distance",
                    "endpoint_x",
                    "endpoint_y",
                    "target_x",
                    "target_y",
                    "z_diff",
                ],
            )
            writer.writeheader()
            writer.writerows(diagnostics_rows)

    if summary_path is not None:
        summary_path.write_text(
            "\\n".join(f"{key}: {value}" for key, value in stats.items()),
            encoding="utf-8",
        )

    return result_roads, stats
