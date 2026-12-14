//! Global-routing tests ported from the C++ suite.

use netlistx_rs::Netlist;
use nnsplace::{
    build_congestion_maps, congestion_percent, make_routed_placement_svg, read_json_edges,
    route_all_nets, NnsConfig, NnsPlacer, Placement, RoutingAnalysis,
};

fn run_p1_32() -> (Netlist, Placement) {
    let netlist = read_json_edges("testcases/p1.json").unwrap();
    let n = netlist.number_of_modules();
    let mut placer = NnsPlacer::new(&netlist, NnsConfig::new(32, 32, 40, 40).unwrap(), &[]);
    let mut place: Placement = [vec![0; n], vec![0; n]];
    placer.init_placement(&mut place, 831);
    placer.io_assign(&mut place);
    let _ = placer.run(&mut place, 2000);
    (netlist, place)
}

fn cut_crossing_total(routing: &RoutingAnalysis) -> i64 {
    routing
        .h
        .iter()
        .flat_map(|row| row.iter())
        .chain(routing.v.iter().flat_map(|row| row.iter()))
        .sum()
}

#[test]
fn every_routed_unit_step_is_counted_exactly_once() {
    let (netlist, place) = run_p1_32();
    let routing = route_all_nets(&netlist, &place, 32, 32, &[]);
    assert!(routing.total_wirelength > 0);
    assert_eq!(routing.total_wirelength, cut_crossing_total(&routing));
}

#[test]
fn x_and_y_runs_decompose_axis_aligned() {
    let (netlist, place) = run_p1_32();
    let routing = route_all_nets(&netlist, &place, 32, 32, &[]);
    assert!(!routing.hsegments.is_empty());
    assert!(!routing.vsegments.is_empty());
    for run in &routing.hsegments {
        assert_eq!(run.y1, run.y2);
        assert_ne!(run.x1, run.x2);
    }
    for run in &routing.vsegments {
        assert_eq!(run.x1, run.x2);
    }
}

#[test]
fn congestion_maps_are_consistent_with_the_cut_counts() {
    let (netlist, place) = run_p1_32();
    let routing = route_all_nets(&netlist, &place, 32, 32, &[]);
    let maps = build_congestion_maps(&routing, 32, 32);
    assert_eq!(maps.x.len(), 32);
    assert_eq!(maps.x[0].len(), 32);
    assert_eq!(maps.y.len(), 32);
    assert_eq!(maps.combined.len(), 32);
    assert_eq!(maps.peak_combined, maps.peak_x.max(maps.peak_y));
    assert!(maps.peak_x > 0);
    assert!(maps.peak_y > 0);
    for r in 0..maps.x.len() {
        for c in 0..maps.x[r].len() {
            assert!(maps.x[r][c] >= 0);
            assert!(maps.y[r][c] >= 0);
            assert_eq!(maps.combined[r][c], maps.x[r][c].max(maps.y[r][c]));
        }
    }
    let px = congestion_percent(&maps.combined);
    assert_eq!(px.len(), 32);
    for row in &px {
        for &value in row {
            assert!((0..=100).contains(&value));
        }
    }
}

#[test]
fn routed_placement_svg_has_one_use_per_module_and_one_line_per_branch() {
    let (netlist, place) = run_p1_32();
    let routing = route_all_nets(&netlist, &place, 32, 32, &[]);
    let svg = make_routed_placement_svg(&netlist, &place, 32, 32, &routing, 40);
    let nmodules = netlist.number_of_modules();
    let uses = svg.matches("<use ").count();
    let lines = svg.matches("<line ").count();
    assert!(svg.starts_with("<svg"));
    assert!(svg.contains("</svg>"));
    assert_eq!(uses, nmodules);
    assert_eq!(lines, routing.hsegments.len() + routing.vsegments.len());
    assert!(lines > 0);
}
