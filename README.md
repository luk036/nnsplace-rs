# nnsplace-rs

No-Nonsense Placement (NNS) for FPGA-style designs, in Rust.

This is a port of the Python [`nnsplace`](https://github.com/luk036/nnsplace)
package and the C++ [`nnsplace-cpp`](https://github.com/luk036/nnsplace-cpp)
library. It provides:

- **Configuration** — grid size, per-axis wire-length weights, reserved
  DSP/SRAM column, line-capacity ratio, and legalisation window knobs.
- **Placement** — a directed flow graph built from a netlist, a random legal
  initial placement, and iterative worst-wirelength (HPWL) minimisation with
  Howard's parametric minimum-cost-flow algorithm.
- **Legalisation** — rectangular minimum-weight bipartite assignment of
  modules to grid slots, with a local +/- window and a global fallback.
- **I/O assignment** — pads are snapped onto the nearest ring edge and spread
  along it.
- **Global routing** — routes every net with the physdes global router,
  reports routed wire length, and derives x / y / combined congestion maps.
- **Figures** — routed-placement and congestion heat-map SVG output.
- **Readers** — node-link JSON netlists (undirected and driver-aware).

## Build and test

The crate depends on the sibling `fractions-rs`, `netlistx-rs`, and
`physdes-rs` crates. They are referenced by `path` (`../fractions-rs`, ...)
so a checkout next to this repository is enough.

```bash
cargo build
cargo test
cargo clippy --all-targets -- -D warnings
cargo fmt --all -- --check
```

## Quick start

```rust
use nnsplace::{
    make_congestion_map_svg, read_json_edges, route_all_nets, build_congestion_maps,
    congestion_percent, NnsConfig, NnsPlacer,
};

let netlist = read_json_edges("testcases/p1.json")?;
let n = netlist.number_of_modules();

let mut placer = NnsPlacer::new(&netlist, NnsConfig::new(32, 32, 40, 40)?, &[]);
let mut place = [vec![0i64; n], vec![0i64; n]];
placer.init_placement(&mut place, 831);
placer.io_assign(&mut place);
let (_iters, worst) = placer.run(&mut place, 2000);

let routing = route_all_nets(&netlist, &place, 32, 32, &[]);
let maps = build_congestion_maps(&routing, 32, 32);
let percent = congestion_percent(&maps.combined);
let svg = make_congestion_map_svg("Congestion (32x32)", &percent, maps.peak_combined);
# Ok::<(), Box<dyn std::error::Error>>(())
```

A runnable version is in `examples/place_and_route.rs`:

```bash
cargo run --example place_and_route
```

## Modules

| Module | Contents |
| --- | --- |
| `placement_cfg` | `NnsConfig`, `ConfigError`, `DEFAULT_RESERVED_COL` |
| `placement` | `NnsPlacer`, `FlowGraph`, `create_flow_graph`, `Placement` |
| `matching` | `min_weight_full_matching`, rectangular Hungarian algorithm |
| `solver` | exact-rational parametric Howard solver (`Ratio`) |
| `readwrite` | `read_json_edges`, `read_directed_json_edges` |
| `global_routing` | `route_all_nets`, congestion maps, SVG figures |

## License

Licensed under either of Apache License, Version 2.0 or MIT license at your
option.
