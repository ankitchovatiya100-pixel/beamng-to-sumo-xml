from pathlib import Path
from typing import List


def write_run_summary(
    output_path: Path,
    input_path: Path,
    raw_road_count: int,
    after_intersection_count: int,
    processed_road_count: int,
    node_count: int,
    edge_count: int,
    pre_component_edges: int,
    component_stats: List[dict],
    intersection_stats: dict,
    bridge_stats: dict,
    args: dict,
) -> None:
    largest_edges = component_stats[0]["edge_count"] if component_stats else 0
    largest_nodes = component_stats[0]["node_count"] if component_stats else 0

    lines = [
        "BeamNG to SUMO Export Summary",
        "=============================",
        "",
        f"Input file: {input_path}",
        f"Raw roads kept after parser/filtering: {raw_road_count}",
        f"Roads after intersection step: {after_intersection_count}",
        f"Road pieces after gap bridging: {processed_road_count}",
        f"Edges before component filtering: {pre_component_edges}",
        f"Final nodes: {node_count}",
        f"Final edges: {edge_count}",
        f"Connected components found: {len(component_stats)}",
        f"Largest component nodes: {largest_nodes}",
        f"Largest component edges: {largest_edges}",
        "",
        "Intersection stats:",
    ]

    for key, value in sorted(intersection_stats.items()):
        lines.append(f"  {key}: {value}")

    lines.extend(["", "Bridge stats:"])

    for key, value in sorted(bridge_stats.items()):
        lines.append(f"  {key}: {value}")

    lines.extend(["", "Arguments:"])

    for key, value in sorted(args.items()):
        lines.append(f"  {key}: {value}")

    output_path.write_text("\\n".join(lines), encoding="utf-8")
