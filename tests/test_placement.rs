//! Placement engine tests ported from the C++ doctest suite.

use netlistx_rs::Netlist;
use nnsplace::{
    create_flow_graph, has_directed_edge, read_json_edges, NnsConfig, NnsPlacer, NodeIdx, Placement,
};

fn build_mock_netlist() -> Netlist {
    // Modules 0..4, nets 0..1, one pad (module 4), mirroring the C++ fixture.
    let mut netlist = Netlist::new();
    for i in 0..5 {
        netlist.add_module(format!("m{i}")).unwrap();
    }
    for i in 0..2 {
        netlist.add_net(format!("n{i}")).unwrap();
    }
    for &(net, module) in &[(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4)] {
        netlist.add_edge(net, module).unwrap();
    }
    netlist.num_pads = 1;
    for i in 0..5 {
        netlist.set_module_weight(i, 1);
    }
    netlist.set_module_weight(4, 0);
    netlist
}

fn build_tiny_netlist() -> Netlist {
    let mut netlist = Netlist::new();
    for i in 0..70 {
        netlist.add_module(format!("m{i}")).unwrap();
    }
    netlist
}

fn make_placements(n: usize) -> Placement {
    [vec![0; n], vec![0; n]]
}

fn check_legal(netlist: &Netlist, place: &Placement, gx: i64, gy: i64) {
    let n = netlist.number_of_modules();
    let num_cells = n - netlist.num_pads;
    let mut occupied = Vec::new();
    for v in 0..n {
        let x = place[0][v];
        let y = place[1][v];
        assert!(
            !occupied.contains(&(x, y)),
            "overlap at ({x}, {y}) for module {v}"
        );
        occupied.push((x, y));
        if v < num_cells {
            assert!(x >= 1 && x <= gx, "cell {v} x={x} outside 1..={gx}");
            assert!(y >= 1 && y <= gy, "cell {v} y={y} outside 1..={gy}");
            assert_ne!(x, 27, "cell {v} in the reserved column");
        } else {
            assert!(
                x == 0 || x == gx + 1 || y == 0 || y == gy + 1,
                "pad {v} at ({x}, {y}) is not on the ring"
            );
        }
    }
}

#[test]
fn config_rejects_bad_dimensions_and_weights() {
    assert!(NnsConfig::new(2, 5, 1, 1).is_err());
    assert!(NnsConfig::new(5, 2, 1, 1).is_err());
    assert!(NnsConfig::new(5, 5, 0, 1).is_err());
    assert!(NnsConfig::new(5, 5, 1, 0).is_err());
    assert!(NnsConfig::with_options(5, 5, 1, 1, Some(0), None, None, None).is_err());
    assert!(NnsConfig::with_options(5, 5, 1, 1, Some(6), None, None, None).is_err());
    assert!(NnsConfig::with_options(10, 8, 2, 3, None, Some(0.0), None, None).is_err());
    assert!(NnsConfig::with_options(10, 8, 2, 3, None, None, Some(0), None).is_err());
    assert!(NnsConfig::with_options(10, 8, 2, 3, None, None, None, Some(0)).is_err());
}

#[test]
fn config_properties() {
    let cfg = NnsConfig::with_options(10, 8, 2, 3, Some(5), None, None, None).unwrap();
    assert_eq!(cfg.grid, [10, 8]);
    assert_eq!(cfg.delta, [2, 3]);
    assert_eq!(cfg.reserved_col, Some(5));
    assert_eq!(cfg.line_cap_ratio, None);
}

#[test]
fn config_default_reserved_column() {
    assert_eq!(NnsConfig::new(30, 30, 1, 1).unwrap().reserved_col, Some(27));
    assert_eq!(NnsConfig::new(10, 10, 1, 1).unwrap().reserved_col, None);
}

#[test]
fn flow_graph_edge_set() {
    let netlist = build_mock_netlist();
    let fg = create_flow_graph(&netlist, &[]);
    let expected: &[(NodeIdx, NodeIdx)] = &[
        (0, 0),
        (0, 1),
        (0, 2),
        (1, 0),
        (1, 1),
        (1, 2),
        (2, 0),
        (2, 1),
        (2, 2),
        (2, 3),
        (2, 4),
        (3, 2),
        (3, 3),
        (3, 4),
        (4, 2),
        (4, 3),
    ];
    for &(u, v) in expected {
        assert!(has_directed_edge(&fg, u, v), "missing edge {u}->{v}");
    }
    let total: usize = fg.adj.iter().map(Vec::len).sum();
    assert_eq!(total, expected.len());
}

#[test]
fn placer_init_and_limits() {
    let netlist = build_mock_netlist();
    let cfg = NnsConfig::new(30, 10, 1, 2).unwrap();
    let placer = NnsPlacer::new(&netlist, cfg, &[]);
    assert_eq!(placer.count[0].len(), 32);
    assert_eq!(placer.count[1].len(), 12);
    assert_eq!(placer.grid_limit, [10, 29]);
    assert_eq!(placer.limit, [10, 29]);
    assert_eq!(placer.ugraph.adj.len(), 5);
}

#[test]
fn cost_and_cost_inverse() {
    let netlist = build_mock_netlist();
    let placer = NnsPlacer::new(&netlist, NnsConfig::new(30, 10, 1, 2).unwrap(), &[]);
    assert_eq!(placer.cost(5, 0), 5);
    assert_eq!(placer.cost(10, 1), 20);
    let f0 = placer.cost_inv(5, 0);
    assert_eq!((f0.numerator(), f0.denominator()), (5, 1));
    let f1 = placer.cost_inv(10, 1);
    assert_eq!((f1.numerator(), f1.denominator()), (5, 1));
}

#[test]
fn wirelength_and_hpwl() {
    let netlist = build_mock_netlist();
    let placer = NnsPlacer::new(&netlist, NnsConfig::new(30, 10, 1, 2).unwrap(), &[]);
    let mut place = make_placements(5);
    for v in 0..5 {
        place[0][v] = v as i64;
        place[1][v] = v as i64;
    }
    assert_eq!(placer.calc_worst_wirelength(&place), 6);
    assert_eq!(placer.calc_worst_wirelength_v(2, &place), 6);
    assert_eq!(placer.calc_worst_wirelength_v(0, &place), 6);
    assert_eq!(placer.calc_total_hull_length(&place[0], 0), 4);
    assert_eq!(placer.calc_total_hull_length(&place[1], 1), 8);
    assert_eq!(placer.calc_total_hpwl(&place), 12);
}

#[test]
fn line_cap_ratio_caps_limit() {
    let netlist = build_mock_netlist();
    let cfg = NnsConfig::with_options(100, 100, 40, 40, None, Some(1.2), None, None).unwrap();
    let placer = NnsPlacer::new(&netlist, cfg, &[]);
    assert_eq!(placer.grid_limit, [100, 99]);
    assert_eq!(placer.limit, [3, 3]);
    assert_eq!(placer.io_limit, [1, 1]);
}

#[test]
fn io_limit_uses_half_the_pads() {
    let netlist = build_mock_netlist();
    let placer = NnsPlacer::new(&netlist, NnsConfig::new(100, 100, 40, 40).unwrap(), &[]);
    assert_eq!(placer.grid_limit, [100, 99]);
    assert_eq!(placer.limit, [100, 99]);
    assert_eq!(placer.io_limit, [1, 1]);
}

#[test]
fn legalize_global_fallback_separates_rows() {
    let netlist = build_tiny_netlist();
    let mut placer = NnsPlacer::new(&netlist, NnsConfig::new(100, 100, 40, 40).unwrap(), &[]);
    let mut place = make_placements(70);
    for v in 0..70 {
        place[0][v] = 20;
        place[1][v] = (v % 10) as i64;
    }
    let lst: Vec<NodeIdx> = (0..70).collect();
    placer.legalize(&lst, &mut place, 1);
    let mut rows: Vec<i64> = place[1].clone();
    rows.sort_unstable();
    rows.dedup();
    assert_eq!(rows.len(), 70);
}

#[test]
fn expected_capped_limit() {
    let netlist = read_json_edges("testcases/p1.json").unwrap();
    let cfg = NnsConfig::with_options(100, 100, 40, 40, None, Some(1.2), None, None).unwrap();
    let placer = NnsPlacer::new(&netlist, cfg, &[]);
    let cap = (752.0f64.sqrt() * 1.2).ceil() as i64;
    assert_eq!(cap, 33);
    assert_eq!(placer.limit, [33, 33]);
    assert_eq!(placer.io_limit, [41, 41]);
}

#[test]
fn placement_p1_capped_stays_legal() {
    for grid in [50i64, 100] {
        let netlist = read_json_edges("testcases/p1.json").unwrap();
        let cfg = NnsConfig::with_options(grid, grid, 40, 40, None, Some(1.2), None, None).unwrap();
        let mut placer = NnsPlacer::new(&netlist, cfg, &[]);
        let mut place = make_placements(netlist.number_of_modules());
        placer.init_placement(&mut place, 831);
        placer.io_assign(&mut place);
        let before = placer.calc_worst_wirelength(&place);
        let result = placer.run(&mut place, 2000);
        assert!(
            result.1 <= before,
            "optimizer must not worsen the seed ({before} -> {})",
            result.1
        );
        check_legal(&netlist, &place, grid, grid);
    }
}

#[test]
fn reads_drawf_and_fix_fixtures() {
    for path in ["testcases/drawf.json", "testcases/fix.json"] {
        let netlist = read_json_edges(path).unwrap();
        assert!(netlist.number_of_modules() > 0, "{path}");
        assert!(netlist.number_of_nets() > 0, "{path}");
        assert!(netlist.num_pads > 0, "{path}");
    }
}

#[test]
fn placement_p1_32_stays_legal() {
    let netlist = read_json_edges("testcases/p1.json").unwrap();
    assert_eq!(netlist.number_of_modules(), 833);
    let mut placer = NnsPlacer::new(&netlist, NnsConfig::new(32, 32, 40, 40).unwrap(), &[]);
    let mut place = make_placements(netlist.number_of_modules());
    placer.init_placement(&mut place, 831);
    placer.io_assign(&mut place);
    let before = placer.calc_worst_wirelength(&place);
    let result = placer.run(&mut place, 2000);
    assert!(result.1 < before, "optimizer should improve the seed");
    check_legal(&netlist, &place, 32, 32);
}
