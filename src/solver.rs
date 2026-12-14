//! Minimum parametric network solver with constrained distance updates.
//!
//! A compact port of the C++ `MinParametricSolver` (Howard's algorithm with
//! predecessor/successor relaxation). The relaxation reads the current
//! distance of the node being updated on every edge, which is what makes the
//! occupancy gate (`update_ok`) see a consistent state.

use std::collections::HashMap;

use fractions::Fraction;

/// Signed coordinate / cost type.
pub type Coord = i64;

/// Exact rational parameter used by Howard's algorithm.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd)]
pub struct Ratio(Fraction<Coord>);

impl Ratio {
    /// Construct a ratio from an integer.
    #[inline]
    pub fn from(value: Coord) -> Self {
        Ratio(Fraction::from(value))
    }

    /// Construct `num / den`.
    #[inline]
    pub fn new(num: Coord, den: Coord) -> Self {
        Ratio(Fraction::new(num, den))
    }

    /// Numerator of the reduced fraction.
    #[inline]
    pub fn numerator(&self) -> Coord {
        *self.0.numerator()
    }

    /// Denominator of the reduced fraction.
    #[inline]
    pub fn denominator(&self) -> Coord {
        *self.0.denominator()
    }

    /// Floor of the ratio as an integer.
    #[inline]
    pub fn floor(&self) -> Coord {
        self.0.floor()
    }

    /// Borrow the underlying `Fraction`.
    #[inline]
    pub fn inner(&self) -> &Fraction<Coord> {
        &self.0
    }
}

impl std::ops::Add for Ratio {
    type Output = Ratio;

    #[inline]
    fn add(self, rhs: Ratio) -> Ratio {
        Ratio(self.0 + rhs.0)
    }
}

impl std::ops::Sub for Ratio {
    type Output = Ratio;

    #[inline]
    fn sub(self, rhs: Ratio) -> Ratio {
        Ratio(self.0 - rhs.0)
    }
}

/// Floor division `a / b` for a positive divisor `b` (Python `//`).
#[inline]
pub fn floor_div(a: Coord, b: Coord) -> Coord {
    if a >= 0 {
        a / b
    } else {
        -(((-a) + b - 1) / b)
    }
}

/// One parametric edge distance: `(ratio - cost) / delta`, floored.
#[inline]
fn distance(ratio: Ratio, weight: Ratio, delta: Coord) -> Ratio {
    let n = ratio.numerator();
    let d = ratio.denominator();
    let c = weight.numerator() * d;
    let den = delta * d;
    Ratio::from(floor_div(n - c, den))
}

/// Mean edge cost of a cycle.
fn zero_cancel(cycle: &[Ratio]) -> Ratio {
    let total: Coord = cycle
        .iter()
        .map(|value| value.numerator() / value.denominator())
        .sum();
    Ratio::new(total, cycle.len() as Coord)
}

fn relax_succ<G, U>(
    arcs: &[Vec<(usize, Ratio)>],
    dist: &mut HashMap<usize, Ratio>,
    get_weight: &G,
    point_to: &mut HashMap<usize, (usize, Ratio)>,
    update_ok: &mut U,
) -> bool
where
    G: Fn(&Ratio) -> Ratio,
    U: FnMut(&Ratio, &Ratio) -> bool,
{
    let mut changed = false;
    for utx in 0..arcs.len() {
        for &(vtx, weight) in &arcs[utx] {
            let weight = get_weight(&weight);
            let du = dist[&utx];
            let distance = dist[&vtx] - weight;
            if du < distance && update_ok(&du, &distance) {
                dist.insert(utx, distance);
                point_to.insert(utx, (vtx, weight));
                changed = true;
            }
        }
    }
    changed
}

fn relax_pred<G, U>(
    arcs: &[Vec<(usize, Ratio)>],
    dist: &mut HashMap<usize, Ratio>,
    get_weight: &G,
    point_to: &mut HashMap<usize, (usize, Ratio)>,
    update_ok: &mut U,
) -> bool
where
    G: Fn(&Ratio) -> Ratio,
    U: FnMut(&Ratio, &Ratio) -> bool,
{
    let mut changed = false;
    for utx in 0..arcs.len() {
        for &(vtx, weight) in &arcs[utx] {
            let weight = get_weight(&weight);
            let du = dist[&utx];
            let dv = dist[&vtx];
            let distance = du + weight;
            if dv > distance && update_ok(&dv, &distance) {
                dist.insert(vtx, distance);
                point_to.insert(vtx, (utx, weight));
                changed = true;
            }
        }
    }
    changed
}

/// Find the start node of every cycle in the policy graph.
fn find_cycles(num_nodes: usize, point_to: &HashMap<usize, (usize, Ratio)>) -> Vec<usize> {
    let mut visited: HashMap<usize, usize> = HashMap::new();
    let mut cycles = Vec::new();
    for vtx in 0..num_nodes {
        if visited.contains_key(&vtx) {
            continue;
        }
        visited.insert(vtx, vtx);
        let mut utx = vtx;
        while let Some(&(next, _)) = point_to.get(&utx) {
            utx = next;
            if let Some(&root) = visited.get(&utx) {
                if root == vtx {
                    cycles.push(utx);
                }
                break;
            }
            visited.insert(utx, vtx);
        }
    }
    cycles
}

/// Reconstruct the edge weights of the cycle starting at `handle`.
fn cycle_weights(handle: usize, point_to: &HashMap<usize, (usize, Ratio)>) -> Vec<Ratio> {
    let mut cycle = Vec::new();
    let mut vtx = handle;
    loop {
        let &(utx, edge) = point_to.get(&vtx).expect("cycle node");
        cycle.push(edge);
        vtx = utx;
        if vtx == handle {
            break;
        }
    }
    cycle
}

/// Run Howard's constrained parametric search.
///
/// `dist` is updated in place; returns the final parameter value. Each
/// candidate update is gated by `update_ok(old_dist, new_dist)`.
pub fn parametric_howard<U>(
    arcs: &[Vec<(usize, Ratio)>],
    dist: &mut HashMap<usize, Ratio>,
    start_ratio: Ratio,
    delta: Coord,
    mut update_ok: U,
) -> Ratio
where
    U: FnMut(&Ratio, &Ratio) -> bool,
{
    let num_nodes = arcs.len();
    let mut ratio = start_ratio;
    let mut ratio_best = ratio;
    let mut reverse = true;
    let mut point_to: HashMap<usize, (usize, Ratio)> = HashMap::new();

    loop {
        let get_weight = |weight: &Ratio| distance(ratio, *weight, delta);
        point_to.clear();
        let mut cycles = Vec::new();
        loop {
            let changed = if reverse {
                relax_succ(arcs, dist, &get_weight, &mut point_to, &mut update_ok)
            } else {
                relax_pred(arcs, dist, &get_weight, &mut point_to, &mut update_ok)
            };
            if !changed {
                break;
            }
            cycles = find_cycles(num_nodes, &point_to);
            if !cycles.is_empty() {
                break;
            }
        }
        reverse = !reverse;

        for handle in cycles {
            let cycle = cycle_weights(handle, &point_to);
            let candidate = zero_cancel(&cycle);
            if candidate > ratio_best {
                ratio_best = candidate;
            }
        }

        if ratio_best <= ratio {
            break;
        }
        ratio = ratio_best;
    }
    ratio
}
