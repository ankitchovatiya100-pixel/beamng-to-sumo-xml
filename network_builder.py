from math import sqrt
from typing import Dict, List, Tuple

from .models import BeamNGRoad, Point3D, SumoEdge, SumoNode


def distance_2d(a: Point3D, b: Point3D) -> float:
    return sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2)


def estimate_lanes(width: float | None, default_lane_width: float) -> int:
    if width is None or width <= 0:
        return 1

    lanes = round(width / default_lane_width)
    return max(1, min(2, lanes))


def _find_or_create_node(
    point: Point3D,
    nodes: Dict[str, SumoNode],
    merge_threshold: float,
) -> str:
    for node_id, node in nodes.items():
        existing = (node.x, node.y, node.z)
        if distance_2d(point, existing) <= merge_threshold:
            return node_id

    node_id = f"n{len(nodes)}"
    nodes[node_id] = SumoNode(node_id=node_id, x=point[0], y=point[1], z=point[2])
    return node_id


def _safe_edge_id(raw_id: str, fallback_index: int) -> str:
    cleaned = "".join(ch if ch.isalnum() or ch in "_-" else "_" for ch in raw_id)
    if not cleaned:
        cleaned = f"road_{fallback_index}"
    return cleaned


def _snap_shape_to_nodes(shape: List[Point3D], from_node: SumoNode, to_node: SumoNode) -> List[Point3D]:
    if len(shape) < 2:
        return shape

    snapped = list(shape)
    snapped[0] = (from_node.x, from_node.y, from_node.z)
    snapped[-1] = (to_node.x, to_node.y, to_node.z)
    return snapped


def build_network(
    roads: List[BeamNGRoad],
    merge_threshold: float,
    default_speed: float,
    default_lane_width: float,
    make_bidirectional: bool = True,
) -> Tuple[List[SumoNode], List[SumoEdge]]:
    node_dict: Dict[str, SumoNode] = {}
    edges: List[SumoEdge] = []

    for road in roads:
        start = road.points[0]
        end = road.points[-1]

        from_id = _find_or_create_node(start, node_dict, merge_threshold)
        to_id = _find_or_create_node(end, node_dict, merge_threshold)

        if from_id == to_id:
            continue

        from_node = node_dict[from_id]
        to_node = node_dict[to_id]

        snapped_shape = _snap_shape_to_nodes(road.points, from_node, to_node)

        lanes = estimate_lanes(road.width, default_lane_width)
        safe_id = _safe_edge_id(road.road_id, len(edges))

        edge = SumoEdge(
            edge_id=f"e{len(edges)}_{safe_id}",
            from_node=from_id,
            to_node=to_id,
            shape=snapped_shape,
            num_lanes=lanes,
            speed=default_speed,
        )
        edges.append(edge)

        if make_bidirectional:
            reverse_shape = list(reversed(snapped_shape))
            reverse_edge = SumoEdge(
                edge_id=f"e{len(edges)}_{safe_id}_rev",
                from_node=to_id,
                to_node=from_id,
                shape=reverse_shape,
                num_lanes=lanes,
                speed=default_speed,
            )
            edges.append(reverse_edge)

    return list(node_dict.values()), edges
