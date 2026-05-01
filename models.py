from dataclasses import dataclass
from typing import List, Tuple, Optional

Point3D = Tuple[float, float, float]


@dataclass
class BeamNGRoad:
    road_id: str
    road_type: str
    points: List[Point3D]
    width: Optional[float] = None
    material: str = ""
    parent: str = ""
    length_2d: float = 0.0
    source_id: str = ""


@dataclass
class SumoNode:
    node_id: str
    x: float
    y: float
    z: float = 0.0


@dataclass
class SumoEdge:
    edge_id: str
    from_node: str
    to_node: str
    shape: List[Point3D]
    num_lanes: int = 1
    speed: float = 13.89
