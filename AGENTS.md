# AGENTS.md - Agent Guidelines for nnsplace-rs

## Project Overview

- **Name**: nnsplace (No-Nonsense Placement) for FPGA-style designs.
- **Type**: Rust library (`src/lib.rs`) porting the Python
  `D:\github\py\nnsplace` package and the C++ `nnsplace-cpp` library.
- **Edition / MSRV**: 2021 / Rust 1.70.
- **Sibling crates** (referenced by `path`): `../fractions-rs`,
  `../netlistx-rs`, `../physdes-rs`.

## Build and Test

```bash
cargo build
cargo test --all-features
cargo clippy --all-targets -- -D warnings
cargo fmt --all -- --check
cargo run --example place_and_route
```

`testcases/` holds `p1.json`, `drawf.json`, `fix.json`, and
`directed_small.json` copied from the C++ test suite.

## Architecture

| Module | Responsibility |
| --- | --- |
| `placement_cfg` | `NnsConfig` validation and defaults (Python semantics) |
| `placement` | flow graph, initial placement, Howard optimisation, legalisation, I/O assignment |
| `matching` | rectangular minimum-weight full matching (Hungarian) |
| `solver` | exact-rational constrained parametric Howard solver |
| `readwrite` | node-link JSON readers (`"edges"` + net drivers) |
| `global_routing` | net routing, cut counts, congestion maps, SVG |

## Direction/Axis Template Convention

Rectilinear operations are written **once** for both directions, with x as the
model:

- The placement pipeline takes `axis: usize` (`0` = x, `1` = y) and
  `optimize` runs axis `0` before axis `1`.
- Do not add `*_x` / `*_y` duplicate bodies.
- Congestion maps derive the x map from horizontal cuts and the y map from
  vertical cuts through the same `build_congestion_maps` loop.
- Genuine x-only constraints (for example the reserved DSP/SRAM column on
  axis `0`) may branch on `axis` locally.
- **Tiny bodies:** if the shared body would be only one or two lines,
  duplicating the x and y terms is usually simpler and clearer. The rule
  targets non-trivial algorithms, not a single arithmetic expression.

## Key Design Notes

- **Local parametric solver**: `solver::parametric_howard` is a compact,
  self-contained port of the C++ `MinParametricSolver`. It re-reads the
  current source distance on every edge, which a stateful occupancy gate
  requires. (The same stale-distance bug was fixed in `digraphx-rs`; this
  crate keeps the exact-rational solver local so `Ratio` stays independent of
  the graph crate's `Zero` trait.)
- **Self loops** are kept in `FlowGraph` (wire-length accounting) but excluded
  from the solver arc skeleton: a zero-cost self loop cannot improve the
  objective, so there is no reason to feed it to the policy graph.
- **Legalisation**: I/O pads are excluded from `legalize_modules`; they live on
  the ring and are handled by `choose_nearest_iopad` / `legalize_iopad`.
- **Config semantics** follow Python: a `None` reserved column falls back to
  `27` only when `grid[0] >= 27`, otherwise nothing is reserved. The C++
  constructor always stores `27`; this port keeps the Python behaviour.
- **Determinism**: the initial shuffle uses a small LCG, not Python's
  `random.shuffle` or C++'s `std::mt19937`. Tests assert legality and
  improvement, not bit-identical placements.

## Related Projects

- [nnsplace (Python)](https://github.com/luk036/nnsplace)
- [nnsplace-cpp](https://github.com/luk036/nnsplace-cpp)
- [physdes-rs](https://github.com/luk036/physdes-rs)
- [netlistx-rs](https://github.com/luk036/netlistx-rs)
- [fractions-rs](https://github.com/luk036/fractions-rs)
