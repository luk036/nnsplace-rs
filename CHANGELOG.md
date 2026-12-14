# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.1.0] - 2026-12-14

### Added

- `NnsConfig` with grid / per-axis delta validation, optional reserved column,
  line-capacity ratio, and neighbourhood knobs.
- `NnsPlacer` with flow-graph construction, seeded initial placement, Howard
  parametric optimisation, minimum-weight legalisation, and I/O assignment.
- Rectangular Hungarian matching (`min_weight_full_matching`).
- A local exact-rational constrained parametric Howard solver.
- Node-link JSON readers (undirected and driver-aware).
- Global routing, cut-count analysis, x / y / combined congestion maps, and
  routed-placement / congestion SVG figures.
- Placement, directed-netlist, and global-routing test suites ported from the
  C++ project.

[Unreleased]: https://github.com/luk036/nnsplace-rs/compare/v0.1.0...HEAD
[0.1.0]: https://github.com/luk036/nnsplace-rs/releases/tag/v0.1.0
