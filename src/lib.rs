//! # nnsplace-rs
//!
//! No-Nonsense Placement (NNS) for FPGA-style designs.
//!
//! Port of the Python `nnsplace` package and the C++ `nnsplace-cpp` library.
//! The placer builds a directed flow graph from a hypergraph netlist,
//! initialises a legal random placement, minimises the worst (HPWL) wire
//! length with Howard's parametric minimum-cost-flow algorithm, legalises the
//! cells with minimum-weight bipartite assignment, and routes the placed
//! netlist to derive congestion maps.
//!
//! ## Example
//!
//! ```
//! use nnsplace::{NnsConfig, NnsPlacer};
//!
//! let cfg = NnsConfig::new(32, 32, 1, 1).unwrap();
//! assert_eq!(cfg.grid, [32, 32]);
//! ```

pub mod global_routing;
pub mod matching;
pub mod placement;
pub mod placement_cfg;
pub mod readwrite;
pub mod solver;

pub use global_routing::{
    build_congestion_maps, congestion_percent, make_congestion_map_svg, make_routed_placement_svg,
    route_all_nets, CongestionMaps, RouteRun, RoutingAnalysis,
};
pub use matching::{min_weight_full_matching, CandidateEdge, Weight};
pub use placement::{
    create_flow_graph, has_directed_edge, Coord, FlowGraph, ModuleSlotData, NnsPlacer, NodeIdx,
    Placement, SimpleNetlist,
};
pub use placement_cfg::{ConfigError, NnsConfig, DEFAULT_RESERVED_COL};
pub use readwrite::{read_directed_json_edges, read_json_edges, DirectedNetlist};
pub use solver::{floor_div, parametric_howard, Ratio};
