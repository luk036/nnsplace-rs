//! Direction-aware netlist tests ported from the C++ suite.

use nnsplace::{create_flow_graph, has_directed_edge, read_directed_json_edges};

#[test]
fn directed_json_exposes_the_net_drivers() {
    let directed = read_directed_json_edges("testcases/directed_small.json").unwrap();
    assert_eq!(directed.netlist.number_of_modules(), 5);
    assert_eq!(directed.netlist.number_of_nets(), 3);
    assert_eq!(directed.netlist.num_pads, 2);
    assert_eq!(directed.net_driver.len(), 3);
    assert_eq!(directed.net_driver[0], Some(0));
    assert_eq!(directed.net_driver[1], Some(3));
    assert_eq!(directed.net_driver[2], Some(4));
}

#[test]
fn directed_flow_graph_omits_sink_to_sink_arcs() {
    let directed = read_directed_json_edges("testcases/directed_small.json").unwrap();
    let flow = create_flow_graph(&directed.netlist, &directed.net_driver);
    assert!(has_directed_edge(&flow, 0, 1));
    assert!(has_directed_edge(&flow, 1, 0));
    assert!(has_directed_edge(&flow, 0, 2));
    assert!(!has_directed_edge(&flow, 1, 2));
    assert!(!has_directed_edge(&flow, 2, 1));
    assert!(has_directed_edge(&flow, 3, 0));
}

#[test]
fn undirected_fallback_keeps_the_all_pairs_clique() {
    let directed = read_directed_json_edges("testcases/directed_small.json").unwrap();
    let flow = create_flow_graph(&directed.netlist, &[]);
    assert!(has_directed_edge(&flow, 1, 2));
    assert!(has_directed_edge(&flow, 2, 1));
}
