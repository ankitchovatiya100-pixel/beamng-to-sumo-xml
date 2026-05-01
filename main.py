import argparse
from pathlib import Path

from src.beamng_parser import parse_beamng_roads
from src.geometry_processing import split_roads_at_conservative_intersections
from src.gap_bridge import bridge_endpoint_gaps
from src.network_builder import build_network
from src.graph_tools import filter_components
from src.sumo_exporter import export_nodes, export_edges
from src.reporting import write_run_summary


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Convert BeamNG Italy road splines to SUMO node-edge files."
    )

    parser.add_argument("--input", required=True, help="Path to BeamNG items.level.json")
    parser.add_argument("--output", required=True, help="Output directory")

    parser.add_argument("--merge-threshold", type=float, default=3.0)
    parser.add_argument("--default-speed", type=float, default=13.89)
    parser.add_argument("--default-lane-width", type=float, default=3.5)
    parser.add_argument("--min-road-length", type=float, default=25.0)
    parser.add_argument("--no-filter", action="store_true")
    parser.add_argument("--bbox", nargs=4, type=float, metavar=("MIN_X", "MIN_Y", "MAX_X", "MAX_Y"))

    parser.add_argument("--enable-intersections", action="store_true")
    parser.add_argument("--intersection-tolerance", type=float, default=0.30)
    parser.add_argument("--grid-size", type=float, default=50.0)
    parser.add_argument("--max-z-diff", type=float, default=2.0)
    parser.add_argument("--min-intersection-angle", type=float, default=30.0)
    parser.add_argument("--endpoint-margin", type=float, default=5.0)
    parser.add_argument("--min-split-spacing", type=float, default=15.0)
    parser.add_argument("--min-split-part-length", type=float, default=20.0)
    parser.add_argument("--max-splits-per-road", type=int, default=10)

    parser.add_argument("--enable-gap-bridging", action="store_true")
    parser.add_argument("--max-bridge-distance", type=float, default=8.0)
    parser.add_argument("--bridge-max-z-diff", type=float, default=3.0)
    parser.add_argument("--projection-margin", type=float, default=5.0)
    parser.add_argument("--min-bridge-length", type=float, default=1.0)
    parser.add_argument("--max-total-bridges", type=int, default=2000)

    parser.add_argument("--keep-largest-component", action="store_true")
    parser.add_argument("--min-component-edges", type=int, default=1)
    parser.add_argument("--no-bidirectional", action="store_true")

    args = parser.parse_args()

    input_path = Path(args.input)
    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)

    bbox = tuple(args.bbox) if args.bbox else None

    print("[1/7] Parsing and filtering BeamNG road objects...")
    roads = parse_beamng_roads(
        path=input_path,
        min_road_length=args.min_road_length,
        use_filtering=not args.no_filter,
        bbox=bbox,
        diagnostics_path=output_dir / "road_filter_diagnostics.csv",
    )

    raw_road_count = len(roads)

    if args.enable_intersections:
        print("[2/7] Running conservative intersection detection...")
        roads, intersection_stats = split_roads_at_conservative_intersections(
            roads=roads,
            tolerance=args.intersection_tolerance,
            grid_size=args.grid_size,
            max_z_diff=args.max_z_diff,
            min_intersection_angle=args.min_intersection_angle,
            endpoint_margin=args.endpoint_margin,
            min_split_spacing=args.min_split_spacing,
            min_split_part_length=args.min_split_part_length,
            max_splits_per_road=args.max_splits_per_road,
            diagnostics_path=output_dir / "intersection_diagnostics.txt",
        )
    else:
        print("[2/7] Intersection splitting disabled.")
        intersection_stats = {"enabled": False}

    after_intersection_count = len(roads)

    if args.enable_gap_bridging:
        print("[3/7] Running endpoint-to-road gap bridging...")
        roads, bridge_stats = bridge_endpoint_gaps(
            roads=roads,
            max_bridge_distance=args.max_bridge_distance,
            max_z_diff=args.bridge_max_z_diff,
            projection_margin=args.projection_margin,
            min_bridge_length=args.min_bridge_length,
            max_total_bridges=args.max_total_bridges,
            grid_size=args.grid_size,
            diagnostics_csv_path=output_dir / "bridge_diagnostics.csv",
            summary_path=output_dir / "bridge_summary.txt",
        )
    else:
        print("[3/7] Gap bridging disabled.")
        bridge_stats = {"enabled": False}

    processed_road_count = len(roads)

    print("[4/7] Building SUMO nodes and edges...")
    nodes, edges = build_network(
        roads=roads,
        merge_threshold=args.merge_threshold,
        default_speed=args.default_speed,
        default_lane_width=args.default_lane_width,
        make_bidirectional=not args.no_bidirectional,
    )

    pre_component_edges = len(edges)

    print("[5/7] Running connected-component analysis...")
    nodes, edges, component_stats = filter_components(
        nodes=nodes,
        edges=edges,
        keep_largest_only=args.keep_largest_component,
        min_component_edges=args.min_component_edges,
        diagnostics_path=output_dir / "component_diagnostics.csv",
    )

    print("[6/7] Exporting SUMO XML files...")
    export_nodes(nodes, output_dir / "nodes.nod.xml")
    export_edges(edges, output_dir / "edges.edg.xml")

    print("[7/7] Writing run summary...")
    write_run_summary(
        output_path=output_dir / "run_summary.txt",
        input_path=input_path,
        raw_road_count=raw_road_count,
        after_intersection_count=after_intersection_count,
        processed_road_count=processed_road_count,
        node_count=len(nodes),
        edge_count=len(edges),
        pre_component_edges=pre_component_edges,
        component_stats=component_stats,
        intersection_stats=intersection_stats,
        bridge_stats=bridge_stats,
        args=vars(args),
    )

    print("")
    print("Done.")
    print(f"Roads kept after parsing/filtering: {raw_road_count}")
    print(f"Roads after intersection step: {after_intersection_count}")
    print(f"Road pieces after gap bridging: {processed_road_count}")
    print(f"Generated nodes: {len(nodes)}")
    print(f"Generated directed edges: {len(edges)}")
    print(f"Output written to: {output_dir}")
    print("")
    print("Next command:")
    print(
        f"netconvert --node-files {output_dir / 'nodes.nod.xml'} "
        f"--edge-files {output_dir / 'edges.edg.xml'} "
        f"--output-file {output_dir / 'network.net.xml'} "
        "--junctions.join --no-turnarounds true"
    )


if __name__ == "__main__":
    main()
