//! "No-nonsense" (NNS) placement engine for FPGA-style designs.
//!
//! Port of the Python `nnsplace.placement` module and the C++
//! `nnsplace/placement.hpp` implementation. It builds a directed flow graph
//! from a hypergraph netlist, generates an initial random placement, then
//! iteratively minimises the worst (HPWL) wire length using Howard's
//! parametric minimum-cost-flow algorithm, legalises module positions with
//! minimum-weight bipartite assignment, and snaps I/O pads onto the grid ring.

use std::collections::HashMap;

use netlistx_rs::Netlist;
use physdes::interval::{Hull, Interval};

use crate::matching::{min_weight_full_matching, CandidateEdge};
use crate::placement_cfg::NnsConfig;
use crate::solver::{floor_div, parametric_howard, Ratio};

/// Signed coordinate / occupancy / cost type.
pub type Coord = i64;
/// Module node identifier.
pub type NodeIdx = usize;
/// A placement: `place[0][v] = x`, `place[1][v] = y`.
pub type Placement = [Vec<Coord>; 2];
/// Alias matching the C++ `SimpleNetlist`.
pub type SimpleNetlist = Netlist;

/// Directed flow graph derived from a netlist (adjacency per module).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FlowGraph {
    /// `adj[v]` holds the sorted, de-duplicated directed neighbours of `v`.
    pub adj: Vec<Vec<NodeIdx>>,
}

impl FlowGraph {
    /// Construct a flow graph from adjacency lists.
    pub fn new(adj: Vec<Vec<NodeIdx>>) -> Self {
        FlowGraph { adj }
    }
}

/// Directed-edge set test helper.
#[inline]
pub fn has_directed_edge(fg: &FlowGraph, u: NodeIdx, v: NodeIdx) -> bool {
    fg.adj
        .get(u)
        .is_some_and(|row| row.binary_search(&v).is_ok())
}

/// Build the flow graph mirroring Python's `create_flow_graph`.
///
/// For every ordered pair `(v1, v2)` inside each net, both directed edges
/// `v1 -> v2` and `v2 -> v1` are added unless module `v2` carries weight zero
/// (an I/O pad). When `net_driver` is provided (one optional driver per net,
/// in net order) only the driver -> sink connections are added.
pub fn create_flow_graph(netlist: &Netlist, net_driver: &[Option<NodeIdx>]) -> FlowGraph {
    let nmod = netlist.number_of_modules();
    let num_nets = netlist.number_of_nets();
    let mut adj = vec![Vec::new(); nmod];

    for net in 0..num_nets {
        let mut verts = netlist.get_net_modules(net);
        verts.sort_unstable();
        verts.dedup();
        if verts.len() < 2 {
            continue;
        }

        if let Some(driver) = net_driver.get(net).copied().flatten() {
            if verts.binary_search(&driver).is_ok() {
                for &sink in &verts {
                    if sink == driver {
                        continue;
                    }
                    if netlist.get_module_weight(driver) == 0
                        && netlist.get_module_weight(sink) == 0
                    {
                        continue; // ignore pad-to-pad connections
                    }
                    if driver < nmod {
                        adj[driver].push(sink);
                    }
                    if sink < nmod {
                        adj[sink].push(driver);
                    }
                }
                continue;
            }
        }

        for &v1 in &verts {
            for &v2 in &verts {
                if netlist.get_module_weight(v2) == 0 {
                    continue;
                }
                if v1 < nmod {
                    adj[v1].push(v2);
                }
                if v2 < nmod {
                    adj[v2].push(v1);
                }
            }
        }
    }

    for row in &mut adj {
        row.sort_unstable();
        row.dedup();
    }
    FlowGraph { adj }
}

/// Pre-computed scoring tables that let a lateral move of one module be
/// evaluated in O(log deg) per candidate slot.
#[derive(Debug, Clone, Default)]
pub struct ModuleSlotData {
    /// Current coordinate along the moving axis.
    pub p0: Coord,
    /// Neighbour coordinates along the moving axis, sorted.
    pub as_: Vec<Coord>,
    /// Prefix maxima of `fixed_cost - delta_axis * coordinate`.
    pub pref: Vec<Coord>,
    /// Suffix maxima of `fixed_cost + delta_axis * coordinate`.
    pub suff: Vec<Coord>,
    /// Worst wire length at `p0`.
    pub w0: Coord,
}

/// Worst wire length of a module placed at coordinate `q`.
#[inline]
fn worst_at(q: Coord, as_: &[Coord], pref: &[Coord], suff: &[Coord], d_ax: Coord) -> Coord {
    let m = as_.len();
    let t = as_.partition_point(|&a| a <= q);
    let mut best = 0;
    if t > 0 {
        best = d_ax * q + pref[t];
    }
    if t < m {
        let cand = suff[t] - d_ax * q;
        if cand > best {
            best = cand;
        }
    }
    best
}

/// Deterministic little LCG used for the initial shuffle.
struct Lcg(u64);

impl Lcg {
    fn new(seed: u32) -> Self {
        Lcg(u64::from(seed))
    }

    fn next_u64(&mut self) -> u64 {
        self.0 = self
            .0
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.0
    }
}

fn shuffle<T>(values: &mut [T], rng: &mut Lcg) {
    for i in (1..values.len()).rev() {
        let j = (rng.next_u64() % (i as u64 + 1)) as usize;
        values.swap(i, j);
    }
}

/// The NNS placer (port of Python's `NnsPlacer` / C++ `NnsPlacer`).
pub struct NnsPlacer<'a> {
    /// The hypergraph netlist to place.
    pub hyprgraph: &'a Netlist,
    /// Placement configuration.
    pub cfg: NnsConfig,
    /// `count[0][c]` = cells on column `c`; `count[1][r]` = cells on row `r`.
    pub count: [Vec<Coord>; 2],
    /// Physical per-line capacity of the core grid on each axis.
    pub grid_limit: [Coord; 2],
    /// Per-line flow cap (capped by `line_cap_ratio`).
    pub limit: [Coord; 2],
    /// Per-edge capacity of the I/O ring.
    pub io_limit: [Coord; 2],
    /// Column reserved for DSP/SRAM.
    pub reserved_col: Option<Coord>,
    /// Flow graph: per-module directed neighbour lists.
    pub ugraph: FlowGraph,
    /// Arc skeleton: `node -> [(neighbour, mutable cost)]`.
    _arcs: Vec<Vec<(NodeIdx, Ratio)>>,
}

impl<'a> NnsPlacer<'a> {
    /// Construct the placer and derive all grid limits.
    pub fn new(netlist: &'a Netlist, config: NnsConfig, net_driver: &[Option<NodeIdx>]) -> Self {
        let ugraph = create_flow_graph(netlist, net_driver);
        let num_modules = netlist.number_of_modules();
        let num_pads = netlist.num_pads;

        let count = [
            vec![0; (config.grid[0] + 2) as usize],
            vec![0; (config.grid[1] + 2) as usize],
        ];
        let reserved_slots = if config.reserved_col.is_some() { 1 } else { 0 };
        let grid_limit = [config.grid[1], config.grid[0] - reserved_slots];
        let limit = if let Some(ratio) = config.line_cap_ratio {
            let num_cells = num_modules.saturating_sub(num_pads) as f64;
            let cap = (num_cells.sqrt() * ratio).ceil() as Coord;
            [grid_limit[0].min(cap), grid_limit[1].min(cap)]
        } else {
            grid_limit
        };
        let io_cap = if num_pads > 0 {
            ((num_pads + 1) / 2) as Coord
        } else {
            grid_limit[0].max(grid_limit[1])
        };
        let io_limit = [grid_limit[0].min(io_cap), grid_limit[1].min(io_cap)];

        let mut arcs = vec![Vec::new(); num_modules];
        for (u, row) in arcs.iter_mut().enumerate() {
            row.reserve(ugraph.adj[u].len());
            for &v in &ugraph.adj[u] {
                // Self loops carry zero cost and cannot improve the objective;
                // they are kept in `ugraph` (wire-length accounting) but not
                // fed to the parametric solver.
                if v != u {
                    row.push((v, Ratio::from(0)));
                }
            }
        }

        let reserved_col = config.reserved_col;
        NnsPlacer {
            hyprgraph: netlist,
            cfg: config,
            count,
            grid_limit,
            limit,
            io_limit,
            reserved_col,
            ugraph,
            _arcs: arcs,
        }
    }

    /// `cost(length, axis) = length * delta[axis]`.
    #[inline]
    pub fn cost(&self, length: Coord, axis: usize) -> Coord {
        length * self.cfg.delta[axis]
    }

    /// Inverse of [`Self::cost`]: the length a cost corresponds to.
    #[inline]
    pub fn cost_inv(&self, cost: Coord, axis: usize) -> Ratio {
        Ratio::new(cost, self.cfg.delta[axis])
    }

    /// Worst HPWL over all directed flow edges.
    pub fn calc_worst_wirelength(&self, place: &Placement) -> Coord {
        let mut worst = 0;
        for (u, row) in self.ugraph.adj.iter().enumerate() {
            for &v in row {
                if u > v {
                    continue;
                }
                let gruv = (0..2)
                    .map(|axis| self.cost((place[axis][v] - place[axis][u]).abs(), axis))
                    .sum::<Coord>();
                worst = worst.max(gruv);
            }
        }
        worst
    }

    /// Worst HPWL of the edges incident to module `v`.
    pub fn calc_worst_wirelength_v(&self, v: NodeIdx, place: &Placement) -> Coord {
        let mut worst = 0;
        for &w in &self.ugraph.adj[v] {
            let gruv = (0..2)
                .map(|axis| self.cost((place[axis][v] - place[axis][w]).abs(), axis))
                .sum::<Coord>();
            worst = worst.max(gruv);
        }
        worst
    }

    /// Total (delta-scaled) hull length of every net along `axis`.
    pub fn calc_total_hull_length(&self, dist: &[Coord], axis: usize) -> Coord {
        let mut total = 0;
        for net in 0..self.hyprgraph.number_of_nets() {
            let mut hull = Interval::new(1_000_000_000_000, -1_000_000_000_000);
            for v in self.hyprgraph.get_net_modules(net) {
                if let Some(&value) = dist.get(v) {
                    hull = hull.hull_with(&value);
                }
            }
            total += hull.measure();
        }
        total * self.cfg.delta[axis]
    }

    /// Sum of both axis hull lengths (half-perimeter wire length).
    pub fn calc_total_hpwl(&self, place: &Placement) -> Coord {
        (0..2)
            .map(|axis| self.calc_total_hull_length(&place[axis], axis))
            .sum()
    }

    /// Snake-fill an initial random legal placement over the grid.
    pub fn init_placement(&mut self, place: &mut Placement, seed: u32) {
        let num_modules = self.hyprgraph.number_of_modules();
        let mut lst: Vec<NodeIdx> = (0..num_modules).collect();
        let mut rng = Lcg::new(seed);
        shuffle(&mut lst, &mut rng);

        let mut col = 1;
        let mut row = 1;
        for v in lst {
            place[0][v] = col;
            place[1][v] = row;
            self.count[0][col as usize] += 1;
            self.count[1][row as usize] += 1;
            if col == self.cfg.grid[0] {
                col = 1;
                row += 1;
            } else {
                col += 1;
            }
            if self.reserved_col == Some(col) {
                col += 1;
            }
        }
        if let Some(reserved) = self.reserved_col {
            assert_eq!(self.count[0][reserved as usize], 0);
        }
        assert!(self.count[0][1] <= self.grid_limit[0]);
        assert!(self.count[1][1] <= self.grid_limit[1]);
    }

    /// One Howard's-algorithm optimization pass along `axis`.
    pub fn apply_howard(&mut self, place: &mut Placement, axis: usize) {
        let oppo = axis ^ 1;
        let delta_op = self.cfg.delta[oppo];
        let mut worst = 0;
        for u in 0..self._arcs.len() {
            for (v, cost) in self._arcs[u].iter_mut() {
                let raw = (place[oppo][*v] - place[oppo][u]).abs();
                *cost = Ratio::from(delta_op * raw);
                worst = worst.max(raw);
            }
        }

        let num_modules = self.hyprgraph.number_of_modules();
        let mut dist: HashMap<NodeIdx, Ratio> = (0..num_modules)
            .map(|v| (v, Ratio::from(place[axis][v])))
            .collect();

        let grid = self.cfg.grid[axis];
        let line = self.limit[axis];
        let count = &mut self.count[axis];
        let mut update_ok = |from_where: &Ratio, to_where: &Ratio| -> bool {
            let from = from_where.floor();
            let to = to_where.floor();
            if to <= 0 || to > grid {
                return false;
            }
            if count[to as usize] >= line {
                return false;
            }
            count[to as usize] += 1;
            count[from as usize] -= 1;
            true
        };

        let _ = parametric_howard(
            &self._arcs,
            &mut dist,
            Ratio::from(worst),
            self.cfg.delta[axis],
            &mut update_ok,
        );

        for v in 0..num_modules {
            place[axis][v] = dist[&v].floor();
        }
        {
            let mut hist = vec![0i64; count.len()];
            for v in 0..num_modules {
                hist[place[axis][v] as usize] += 1;
            }
            assert_eq!(&hist[..], &count[..], "count mismatch after apply_howard");
        }
    }

    /// Score tables allowing O(log deg) moves for module `v`.
    pub fn module_slot_data(&self, v: NodeIdx, place: &Placement, axis: usize) -> ModuleSlotData {
        let p0 = place[axis][v];
        let nbrs: Vec<NodeIdx> = self.ugraph.adj[v]
            .iter()
            .copied()
            .filter(|&w| w != v)
            .collect();
        if nbrs.is_empty() {
            return ModuleSlotData {
                p0,
                ..ModuleSlotData::default()
            };
        }

        let oppo = axis ^ 1;
        let o0 = place[oppo][v];
        let d_ax = self.cfg.delta[axis];
        let d_op = self.cfg.delta[oppo];

        let mut pairs: Vec<(Coord, Coord)> = nbrs
            .iter()
            .map(|&w| (place[axis][w], d_op * (o0 - place[oppo][w]).abs()))
            .collect();
        pairs.sort_by_key(|&(coord, _)| coord);

        let m = pairs.len();
        let as_: Vec<Coord> = pairs.iter().map(|&(coord, _)| coord).collect();

        let mut pref = vec![0; m + 1];
        let mut mx = pairs[0].1 - d_ax * pairs[0].0;
        pref[1] = mx;
        for t in 2..=m {
            let c = pairs[t - 1].1 - d_ax * pairs[t - 1].0;
            mx = mx.max(c);
            pref[t] = mx;
        }

        let mut suff = vec![0; m + 1];
        let mut mx = pairs[m - 1].1 + d_ax * pairs[m - 1].0;
        suff[m - 1] = mx;
        for t in (0..m - 1).rev() {
            let c = pairs[t].1 + d_ax * pairs[t].0;
            mx = mx.max(c);
            suff[t] = mx;
        }

        let w0 = worst_at(p0, &as_, &pref, &suff, d_ax);
        ModuleSlotData {
            p0,
            as_,
            pref,
            suff,
            w0,
        }
    }

    /// Add module -> slot candidate edges for window radii `[r_start, r_stop]`.
    pub fn add_radius_edges(
        &self,
        _lst: &[NodeIdx],
        candidates: &mut [Vec<CandidateEdge>],
        data: &[ModuleSlotData],
        axis: usize,
        r_start: Coord,
        r_stop: Coord,
    ) {
        let grid = self.cfg.grid[axis];
        let nmod = self.hyprgraph.number_of_modules() as Coord;
        let d_ax = self.cfg.delta[axis];
        let reserved = axis == 0;
        for ring in r_start..=r_stop {
            for (k, sd) in data.iter().enumerate() {
                let p0 = sd.p0;
                let q0 = p0 + nmod;
                let mut q = p0 - ring;
                if q > 0 && (!reserved || self.reserved_col != Some(q)) {
                    let w1 = if sd.as_.is_empty() {
                        0
                    } else {
                        worst_at(q, &sd.as_, &sd.pref, &sd.suff, d_ax)
                    };
                    candidates[k].push(((q0 - ring) as usize, w1 - sd.w0));
                }
                q = p0 + ring;
                if q <= grid && (!reserved || self.reserved_col != Some(q)) {
                    let w1 = if sd.as_.is_empty() {
                        0
                    } else {
                        worst_at(q, &sd.as_, &sd.pref, &sd.suff, d_ax)
                    };
                    candidates[k].push(((q0 + ring) as usize, w1 - sd.w0));
                }
            }
        }
    }

    /// Connect every module to every free slot (global fallback).
    pub fn add_all_slots(
        &self,
        lst: &[NodeIdx],
        candidates: &mut [Vec<CandidateEdge>],
        place: &mut Placement,
        axis: usize,
    ) {
        let grid = self.cfg.grid[axis];
        let nmod = self.hyprgraph.number_of_modules() as Coord;
        for (k, &v) in lst.iter().enumerate() {
            let p0 = place[axis][v];
            let w0 = self.calc_worst_wirelength_v(v, place);
            for pos in 1..=grid {
                if axis == 0 && self.reserved_col == Some(pos) {
                    continue;
                }
                place[axis][v] = pos;
                let w1 = self.calc_worst_wirelength_v(v, place);
                candidates[k].push(((pos + nmod) as usize, w1 - w0));
            }
            place[axis][v] = p0;
        }
    }

    /// Move modules to their matched slot coordinates and fix counts.
    fn apply_matches(
        &mut self,
        lst: &[NodeIdx],
        slot_of: &[usize],
        place: &mut Placement,
        axis: usize,
    ) {
        let nmod = self.hyprgraph.number_of_modules() as Coord;
        let dist = &mut place[axis];
        for (k, &v) in lst.iter().enumerate() {
            let q = slot_of[k] as Coord - nmod;
            if dist[v] == q {
                continue;
            }
            self.count[axis][dist[v] as usize] -= 1;
            self.count[axis][q as usize] += 1;
            dist[v] = q;
        }
    }

    /// Reassign `lst` so every module owns a distinct position.
    pub fn legalize(&mut self, lst: &[NodeIdx], place: &mut Placement, axis: usize) {
        let nmod = self.hyprgraph.number_of_modules() as Coord;
        let m = lst.len();
        let data: Vec<ModuleSlotData> = lst
            .iter()
            .map(|&v| self.module_slot_data(v, place, axis))
            .collect();

        // Module -> slot-node candidate edges, indexed by position in `lst`.
        let mut candidates: Vec<Vec<CandidateEdge>> = vec![Vec::new(); m];
        for (k, &v) in lst.iter().enumerate() {
            let q = place[axis][v] + nmod;
            if axis == 0 && self.reserved_col == Some(place[axis][v]) {
                continue;
            }
            candidates[k].push((q as usize, 0)); // stay put
        }

        // Primary strategy: grow a +/- radius window until an assignment exists.
        let neighborhood = self.cfg.neighborhood.unwrap_or(11);
        let max_neighborhood = self.cfg.max_neighborhood.unwrap_or(50);
        let grid = self.cfg.grid[axis];
        self.add_radius_edges(lst, &mut candidates, &data, axis, 1, neighborhood - 1);
        let mut ring = neighborhood;
        while ring < max_neighborhood {
            if let Some(matched) = min_weight_full_matching(&candidates) {
                self.apply_matches(lst, &matched, place, axis);
                return;
            }
            // Once the window spans the whole line it can no longer gain a
            // slot, so fall through to the global fallback instead.
            if ring >= grid {
                break;
            }
            self.add_radius_edges(lst, &mut candidates, &data, axis, ring, ring);
            ring += 1;
        }

        // Fallback: every free slot along the axis.
        let mut global = candidates.clone();
        self.add_all_slots(lst, &mut global, place, axis);
        if let Some(matched) = min_weight_full_matching(&global) {
            self.apply_matches(lst, &matched, place, axis);
        } else {
            panic!(
                "Failed to legalize {} modules on axis {} of grid {}x{}: not enough free slots for the bucket (reserved_col={:?}).",
                m, axis, self.cfg.grid[0], self.cfg.grid[1], self.reserved_col
            );
        }
    }

    /// Legalize every non-empty bucket of equal cross-axis coordinates.
    ///
    /// I/O pads are excluded: they live on the ring and are handled by
    /// [`Self::choose_nearest_iopad`] / [`Self::legalize_iopad`], so a ring
    /// column holding more pads than interior rows cannot stall the cell
    /// legalizer.
    pub fn legalize_modules(&mut self, place: &mut Placement, axis: usize) {
        let grid_cross = self.cfg.grid[axis ^ 1];
        let num_cells = self.ugraph.adj.len() - self.hyprgraph.num_pads;
        let mut buckets: Vec<Vec<NodeIdx>> = vec![Vec::new(); (grid_cross + 2) as usize];
        for v in 0..num_cells {
            buckets[place[axis ^ 1][v] as usize].push(v);
        }
        for bucket in buckets {
            if !bucket.is_empty() {
                self.legalize(&bucket, place, axis);
            }
        }
    }

    /// Choose the ring edge + position nearest to pad `vp`.
    pub fn choose_nearest_iopad_vp(
        &self,
        place: &Placement,
        vp: NodeIdx,
        axis: usize,
    ) -> (i32, Option<Coord>, Option<Coord>) {
        let oppo = axis ^ 1;
        let dx = self.cfg.delta[axis];
        let dy = self.cfg.delta[oppo];
        let grid = self.cfg.grid[axis];

        let mut max0 = -1_000_000_000_000;
        let mut min0 = 1_000_000_000_000;
        let mut max1 = -1_000_000_000_000;
        let mut min1 = 1_000_000_000_000;
        for &vi in &self.ugraph.adj[vp] {
            let li0 = dx * place[axis][vi];
            let li1 = dx * (grid - place[axis][vi]);
            let ui = dy * place[oppo][vi];
            max0 = max0.max(ui + li0);
            min0 = min0.min(ui - li0);
            max1 = max1.max(ui + li1);
            min1 = min1.min(ui - li1);
        }
        let worst0 = floor_div(max0 - min0 + 1, 2);
        let pos0 = floor_div(max0 + min0, 2 * dx);
        let worst1 = floor_div(max1 - min1 + 1, 2);
        let pos1 = floor_div(max1 + min1, 2 * dx);

        let full0 = self.count[axis][0] >= self.io_limit[axis];
        let full1 = self.count[axis][(grid + 1) as usize] >= self.io_limit[axis];
        if full0 && full1 {
            return (2, None, None);
        }
        let pick0 = if full0 != full1 {
            !full0
        } else {
            worst0 <= worst1
        };
        if pick0 {
            (0, Some(pos0), Some(worst0))
        } else {
            (1, Some(pos1), Some(worst1))
        }
    }

    /// Snap every I/O pad onto the nearest ring edge.
    pub fn choose_nearest_iopad(&mut self, place: &mut Placement) {
        let n = self.hyprgraph.number_of_modules();
        let num_pads = self.hyprgraph.num_pads;
        let grid_x = self.cfg.grid[0];
        let grid_y = self.cfg.grid[1];
        for vp in n - num_pads..n {
            let (which_x, posy, worstx) = self.choose_nearest_iopad_vp(place, vp, 0);
            let (which_y, posx, worsty) = self.choose_nearest_iopad_vp(place, vp, 1);

            self.count[0][place[0][vp] as usize] -= 1;
            self.count[1][place[1][vp] as usize] -= 1;

            let full_x = which_x == 2;
            let full_y = which_y == 2;
            if full_x && full_y {
                panic!("Not enough I/O area!!!");
            }

            if full_x {
                place[1][vp] = if which_y == 0 { 0 } else { grid_y + 1 };
                place[0][vp] = posx.expect("x position is available");
            } else if full_y || worstx.expect("worst x") <= worsty.expect("worst y") {
                place[0][vp] = if which_x == 0 { 0 } else { grid_x + 1 };
                place[1][vp] = posy.expect("y position is available");
            } else {
                place[1][vp] = if which_y == 0 { 0 } else { grid_y + 1 };
                place[0][vp] = posx.expect("x position is available");
            }

            self.count[1][place[1][vp] as usize] += 1;
            self.count[0][place[0][vp] as usize] += 1;
        }
    }

    /// Spread the pads sitting on either `axis` ring edge.
    pub fn legalize_iopad(&mut self, place: &mut Placement, axis: usize) {
        let mut buckets: [Vec<NodeIdx>; 2] = [Vec::new(), Vec::new()];
        let n = self.hyprgraph.number_of_modules();
        let num_pads = self.hyprgraph.num_pads;
        let ring = self.cfg.grid[axis] + 1;
        for (v, &value) in place[axis].iter().enumerate().take(n).skip(n - num_pads) {
            if value == 0 {
                buckets[0].push(v);
            } else if value == ring {
                buckets[1].push(v);
            }
        }
        if !buckets[0].is_empty() {
            let bucket = std::mem::take(&mut buckets[0]);
            self.legalize(&bucket, place, axis ^ 1);
        }
        if !buckets[1].is_empty() {
            let bucket = std::mem::take(&mut buckets[1]);
            self.legalize(&bucket, place, axis ^ 1);
        }
    }

    /// Choose nearest pads then spread each ring edge.
    pub fn io_assign(&mut self, place: &mut Placement) {
        self.choose_nearest_iopad(place);
        self.legalize_iopad(place, 0);
        self.legalize_iopad(place, 1);
    }

    /// One axis pass: Howard optimization + legalization + pad snap.
    pub fn optimize_axis(&mut self, place: &mut Placement, axis: usize) {
        self.apply_howard(place, axis);
        self.legalize_modules(place, axis ^ 1);
        self.choose_nearest_iopad(place);
    }

    /// Iterate both axes until the worst wire length stops improving.
    pub fn optimize(&mut self, place: &mut Placement, max_iters: usize) -> (usize, Coord) {
        let mut worst0 = self.calc_worst_wirelength(place);
        let mut state = (place.clone(), self.count.clone());
        for niter in 0..max_iters {
            self.optimize_axis(place, 0);
            self.optimize_axis(place, 1);
            let worst1 = self.calc_worst_wirelength(place);
            if worst1 >= worst0 {
                place.clone_from(&state.0);
                self.count.clone_from(&state.1);
                return (niter, worst0);
            }
            worst0 = worst1;
            state = (place.clone(), self.count.clone());
        }
        (max_iters, worst0)
    }

    /// Full placement run: optimize then re-assign the I/O pads.
    pub fn run(&mut self, place: &mut Placement, max_iters: usize) -> (usize, Coord) {
        let mut worst0 = self.calc_worst_wirelength(place);
        let mut state = (place.clone(), self.count.clone());
        for niter in 0..max_iters {
            let _ = self.optimize(place, max_iters);
            self.io_assign(place);
            let worst1 = self.calc_worst_wirelength(place);
            if worst1 >= worst0 {
                place.clone_from(&state.0);
                self.count.clone_from(&state.1);
                return (niter, worst0);
            }
            worst0 = worst1;
            state = (place.clone(), self.count.clone());
        }
        (max_iters, worst0)
    }
}
