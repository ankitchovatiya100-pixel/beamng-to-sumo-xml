import csv
from collections import defaultdict, deque
from pathlib import Path
from typing import Dict, List, Set, Tuple, Optional

from .models import SumoEdge, SumoNode


def _find_components(nodes: List[SumoNode], edges: List[SumoEdge]) -> Tuple[Dict[str, int], List[dict]]:
    adjacency: Dict[str, Set[str]] = defaultdict(set)

    for node in nodes:
        adjacency[node.node_id]

    for edge in edges:
        adjacency[edge.from_node].add(edge.to_node)
        adjacency[edge.to_node].add(edge.from_node)

    node_to_component: Dict[str, int] = {}
    component_stats: List[dict] = []

    component_id = 0

    for node_id in adjacency:
        if node_id in node_to_component:
            continue

        queue = deque([node_id])
        node_to_component[node_id] = component_id
        component_nodes = []

        while queue:
            current = queue.popleft()
            component_nodes.append(current)

            for neighbor in adjacency[current]:
                if neighbor not in node_to_component:
                    node_to_component[neighbor] = component_id
                    queue.append(neighbor)

        node_set = set(component_nodes)
        component_edge_count = 0

        for edge in edges:
            if edge.from_node in node_set and edge.to_node in node_set:
                component_edge_count += 1

        component_stats.append(
            {
                "component_id": component_id,
                "node_count": len(component_nodes),
                "edge_count": component_edge_count,
            }
        )

        component_id += 1

    component_stats.sort(key=lambda row: row["edge_count"], reverse=True)

    return node_to_component, component_stats


def filter_components(
    nodes: List[SumoNode],
    edges: List[SumoEdge],
    keep_largest_only: bool = False,
    min_component_edges: int = 1,
    diagnostics_path: Optional[Path] = None,
) -> Tuple[List[SumoNode], List[SumoEdge], List[dict]]:
    if not nodes:
        return nodes, edges, []

    node_to_component, component_stats = _find_components(nodes, edges)

    largest_component = component_stats[0]["component_id"] if component_stats else None

    if diagnostics_path is not None:
        diagnostics_path.parent.mkdir(parents=True, exist_ok=True)
        with diagnostics_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=["component_id", "node_count", "edge_count", "kept"])
            writer.writeheader()

            for row in component_stats:
                kept = True
                if keep_largest_only and row["component_id"] != largest_component:
                    kept = False
                if row["edge_count"] < min_component_edges:
                    kept = False

                writer.writerow(
                    {
                        "component_id": row["component_id"],
                        "node_count": row["node_count"],
                        "edge_count": row["edge_count"],
                        "kept": kept,
                    }
                )

    kept_component_ids = set()

    for row in component_stats:
        if keep_largest_only and row["component_id"] != largest_component:
            continue

        if row["edge_count"] < min_component_edges:
            continue

        kept_component_ids.add(row["component_id"])

    kept_nodes = [
        node
        for node in nodes
        if node_to_component.get(node.node_id) in kept_component_ids
    ]

    kept_node_ids = {node.node_id for node in kept_nodes}

    kept_edges = [
        edge
        for edge in edges
        if edge.from_node in kept_node_ids and edge.to_node in kept_node_ids
    ]

    print(f"[DEBUG] Connected components: {len(component_stats)}")
    if component_stats:
        print(f"[DEBUG] Largest component edges: {component_stats[0]['edge_count']}")
    print(f"[DEBUG] Edges after component filtering: {len(kept_edges)}")

    return kept_nodes, kept_edges, component_stats
