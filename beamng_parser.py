import csv
import json
import math
from pathlib import Path
from typing import Any, Iterable, List, Optional, Tuple

from .models import BeamNGRoad, Point3D


ALLOWED_MATERIAL_KEYWORDS = [
    "asphalt_overlay",
    "road_variation",
]

EXCLUDED_MATERIAL_KEYWORDS = [
    "crack",
    "tread",
    "damage",
    "damaged",
    "edge",
    "wear",
    "worn",
    "clean",
    "mark",
    "line",
]


def _load_json_objects(text: str) -> List[Any]:
    text = text.strip()

    try:
        data = json.loads(text)
        return [data]
    except json.JSONDecodeError:
        pass

    decoder = json.JSONDecoder()
    objects = []
    index = 0

    while index < len(text):
        while index < len(text) and text[index].isspace():
            index += 1

        if index >= len(text):
            break

        try:
            obj, next_index = decoder.raw_decode(text, index)
            objects.append(obj)
            index = next_index
        except json.JSONDecodeError:
            index += 1

    return objects


def _walk_dicts(value: Any) -> Iterable[dict]:
    if isinstance(value, dict):
        yield value
        for child in value.values():
            yield from _walk_dicts(child)

    elif isinstance(value, list):
        for item in value:
            yield from _walk_dicts(item)


def _extract_points_and_width(nodes: list) -> Tuple[List[Point3D], Optional[float]]:
    points: List[Point3D] = []
    widths: List[float] = []

    for node in nodes:
        if not isinstance(node, list) or len(node) < 3:
            continue

        try:
            x = float(node[0])
            y = float(node[1])
            z = float(node[2])
            points.append((x, y, z))

            if len(node) >= 4:
                widths.append(float(node[3]))
        except (TypeError, ValueError):
            continue

    avg_width = sum(widths) / len(widths) if widths else None
    return points, avg_width


def road_length_2d(points: List[Point3D]) -> float:
    total = 0.0

    for a, b in zip(points, points[1:]):
        total += math.hypot(a[0] - b[0], a[1] - b[1])

    return total


def _inside_bbox(points: List[Point3D], bbox: Optional[Tuple[float, float, float, float]]) -> bool:
    if bbox is None:
        return True

    min_x, min_y, max_x, max_y = bbox
    for x, y, _z in points:
        if min_x <= x <= max_x and min_y <= y <= max_y:
            return True

    return False


def _filter_decision(
    obj: dict,
    points: List[Point3D],
    min_road_length: float,
    use_filtering: bool,
    bbox: Optional[Tuple[float, float, float, float]],
) -> Tuple[bool, str]:
    road_class = obj.get("class", "")
    nodes = obj.get("nodes")
    parent = obj.get("__parent", "").lower()
    material = obj.get("material", "").lower()

    if road_class not in {"DecalRoad", "MeshRoad"}:
        return False, "not_road_class"

    if not isinstance(nodes, list) or len(nodes) < 2:
        return False, "not_enough_nodes"

    if len(points) < 2:
        return False, "not_enough_valid_points"

    if not _inside_bbox(points, bbox):
        return False, "outside_bbox"

    length = road_length_2d(points)

    if length < min_road_length:
        return False, "too_short"

    if not use_filtering:
        return True, "kept_no_filter"

    if "road_details" not in parent:
        return False, "wrong_parent"

    if any(keyword in material for keyword in EXCLUDED_MATERIAL_KEYWORDS):
        return False, "excluded_material"

    if not any(keyword in material for keyword in ALLOWED_MATERIAL_KEYWORDS):
        return False, "not_allowed_material"

    return True, "kept"


def parse_beamng_roads(
    path: Path,
    min_road_length: float = 25.0,
    use_filtering: bool = True,
    bbox: Optional[Tuple[float, float, float, float]] = None,
    diagnostics_path: Optional[Path] = None,
) -> List[BeamNGRoad]:
    text = path.read_text(encoding="utf-8", errors="ignore")
    loaded_objects = _load_json_objects(text)

    roads: List[BeamNGRoad] = []
    diagnostics_rows = []

    total_road_candidates = 0

    for loaded in loaded_objects:
        for obj in _walk_dicts(loaded):
            if obj.get("class") not in {"DecalRoad", "MeshRoad"}:
                continue

            total_road_candidates += 1

            nodes = obj.get("nodes", [])
            points, avg_width = _extract_points_and_width(nodes)
            length = road_length_2d(points) if len(points) >= 2 else 0.0

            keep, reason = _filter_decision(
                obj=obj,
                points=points,
                min_road_length=min_road_length,
                use_filtering=use_filtering,
                bbox=bbox,
            )

            diagnostics_rows.append(
                {
                    "keep": keep,
                    "reason": reason,
                    "id": obj.get("persistentId", ""),
                    "class": obj.get("class", ""),
                    "parent": obj.get("__parent", ""),
                    "material": obj.get("material", ""),
                    "nodes": len(nodes) if isinstance(nodes, list) else 0,
                    "valid_points": len(points),
                    "width": f"{avg_width:.3f}" if avg_width is not None else "",
                    "length_2d": f"{length:.3f}",
                }
            )

            if not keep:
                continue

            road_id = obj.get("persistentId", f"road_{len(roads)}")

            roads.append(
                BeamNGRoad(
                    road_id=road_id,
                    source_id=road_id,
                    road_type=obj.get("class", "DecalRoad"),
                    points=points,
                    width=avg_width,
                    material=obj.get("material", ""),
                    parent=obj.get("__parent", ""),
                    length_2d=length,
                )
            )

    if diagnostics_path is not None:
        diagnostics_path.parent.mkdir(parents=True, exist_ok=True)

        with diagnostics_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(
                f,
                fieldnames=[
                    "keep",
                    "reason",
                    "id",
                    "class",
                    "parent",
                    "material",
                    "nodes",
                    "valid_points",
                    "width",
                    "length_2d",
                ],
            )
            writer.writeheader()
            writer.writerows(diagnostics_rows)

    print(f"[DEBUG] Total road candidates: {total_road_candidates}")
    print(f"[DEBUG] Roads kept after filtering: {len(roads)}")

    rejected = {}
    for row in diagnostics_rows:
        if row["keep"] is False:
            rejected[row["reason"]] = rejected.get(row["reason"], 0) + 1

    for reason, count in sorted(rejected.items()):
        print(f"[DEBUG] Rejected {reason}: {count}")

    return roads
