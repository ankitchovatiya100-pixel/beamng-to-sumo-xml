import xml.etree.ElementTree as ET
from pathlib import Path
from typing import List

from .models import SumoEdge, SumoNode


def _indent(elem: ET.Element, level: int = 0) -> None:
    i = "\\n" + level * "  "
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + "  "
        for child in elem:
            _indent(child, level + 1)
        if not child.tail or not child.tail.strip():
            child.tail = i
    if level and (not elem.tail or not elem.tail.strip()):
        elem.tail = i


def export_nodes(nodes: List[SumoNode], output_path: Path) -> None:
    root = ET.Element("nodes")

    for node in nodes:
        ET.SubElement(
            root,
            "node",
            {
                "id": node.node_id,
                "x": f"{node.x:.3f}",
                "y": f"{node.y:.3f}",
                "type": "priority",
            },
        )

    _indent(root)
    tree = ET.ElementTree(root)
    tree.write(output_path, encoding="utf-8", xml_declaration=True)


def export_edges(edges: List[SumoEdge], output_path: Path) -> None:
    root = ET.Element("edges")

    for edge in edges:
        shape = " ".join(f"{p[0]:.3f},{p[1]:.3f}" for p in edge.shape)

        ET.SubElement(
            root,
            "edge",
            {
                "id": edge.edge_id,
                "from": edge.from_node,
                "to": edge.to_node,
                "numLanes": str(edge.num_lanes),
                "speed": f"{edge.speed:.2f}",
                "shape": shape,
            },
        )

    _indent(root)
    tree = ET.ElementTree(root)
    tree.write(output_path, encoding="utf-8", xml_declaration=True)
