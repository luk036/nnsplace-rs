//! Rectangular minimum-weight full (assignment) matching.
//!
//! Port of `nnsplace/matching.hpp` / `matching.cpp`: assign every module
//! (row) to a distinct candidate slot (column) so the sum of edge weights is
//! minimal, or report that no full assignment exists. Costs may be negative.

use std::collections::HashMap;

/// Edge weight used by the assignment solver.
pub type Weight = i64;

/// A module -> slot candidate edge: `(slot node id, cost delta)`.
pub type CandidateEdge = (usize, Weight);

/// Sentinel larger than any achievable sum of real candidate weights.
const K_BIG: Weight = 1 << 40;

/// Maximum cost an edge contributes before the instance is infeasible.
const K_BIG_THRESHOLD: Weight = K_BIG / 2;

/// O(n^3) Hungarian algorithm for a rectangular `m x n` cost matrix.
///
/// Finds the minimum-cost assignment of all `m` rows (`m <= n`) to distinct
/// columns. Missing edges must carry a large cost. `cost` is 1-indexed in the
/// classic formulation.
fn hungarian<F>(m: usize, n: usize, cost: F) -> Vec<usize>
where
    F: Fn(usize, usize) -> Weight,
{
    let mut u = vec![0 as Weight; m + 1];
    let mut v = vec![0 as Weight; n + 1];
    let mut p = vec![0usize; n + 1]; // p[col] = matched row (0 = free)
    let mut way = vec![0usize; n + 1];
    let mut minv = vec![K_BIG; n + 1];
    let mut used = vec![false; n + 1];

    for i in 1..=m {
        p[0] = i;
        let mut j0 = 0usize;
        minv.iter_mut().for_each(|value| *value = K_BIG);
        used.iter_mut().for_each(|value| *value = false);
        loop {
            used[j0] = true;
            let i0 = p[j0];
            let mut delta = K_BIG;
            let mut j1 = 0usize;
            for j in 1..=n {
                if used[j] {
                    continue;
                }
                let cur = cost(i0, j) - u[i0] - v[j];
                if cur < minv[j] {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if minv[j] < delta {
                    delta = minv[j];
                    j1 = j;
                }
            }
            for j in 0..=n {
                if used[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }
        loop {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
            if j0 == 0 {
                break;
            }
        }
    }

    let mut result = vec![n; m];
    for j in 1..=n {
        if p[j] != 0 {
            result[p[j] - 1] = j - 1;
        }
    }
    result
}

/// Kuhn DFS augmenting-path step.
fn try_kuhn(
    v: usize,
    edges: &[Vec<usize>],
    col_row: &mut [usize],
    seen: &mut [bool],
    free: usize,
) -> bool {
    for &to in &edges[v] {
        if seen[to] {
            continue;
        }
        seen[to] = true;
        if col_row[to] == free || try_kuhn(col_row[to], edges, col_row, seen, free) {
            col_row[to] = v;
            return true;
        }
    }
    false
}

/// Cheap feasibility test: does a full (row-covering) matching exist?
fn has_full_matching(edges: &[Vec<usize>]) -> bool {
    let m = edges.len();
    let mut n = 0usize;
    for row in edges {
        for &col in row {
            n = n.max(col + 1);
        }
    }
    if n < m {
        return false;
    }
    let mut col_row = vec![n; n];
    let mut seen = vec![false; n];
    for v in 0..m {
        seen.iter_mut().for_each(|value| *value = false);
        if !try_kuhn(v, edges, &mut col_row, &mut seen, n) {
            return false;
        }
    }
    true
}

/// Rectangular minimum-weight full matching over module -> slot edges.
///
/// Returns, for each module, the chosen distinct slot-node id, or `None` when
/// no full assignment exists.
pub fn min_weight_full_matching(candidates: &[Vec<CandidateEdge>]) -> Option<Vec<usize>> {
    let m = candidates.len();
    if m == 0 {
        return Some(Vec::new());
    }

    // Collect distinct slot-node ids and map them to dense columns,
    // preserving first-seen order (the Hungarian tie-break depends on it).
    let mut columns: Vec<usize> = Vec::new();
    let mut col_of: HashMap<usize, usize> = HashMap::new();
    for row in candidates {
        for &(slot, _weight) in row {
            if let std::collections::hash_map::Entry::Vacant(entry) = col_of.entry(slot) {
                entry.insert(columns.len());
                columns.push(slot);
            }
        }
    }
    let n = columns.len();
    if n < m {
        return None;
    }

    // Sparse rows + cheap feasibility test first: skip the dense matrix build
    // whenever the instance is infeasible (the common case while the
    // legaliser widens its window one ring at a time).
    let mut sparse = vec![Vec::new(); m];
    for (r, row) in candidates.iter().enumerate() {
        for &(slot, _weight) in row {
            sparse[r].push(col_of[&slot]);
        }
    }
    if !has_full_matching(&sparse) {
        return None;
    }

    // Flat row-major dense weights: K_BIG marks a missing edge.
    let mut dense = vec![K_BIG; m * n];
    for (r, row) in candidates.iter().enumerate() {
        for &(slot, weight) in row {
            dense[r * n + col_of[&slot]] = weight;
        }
    }

    let assigned = hungarian(m, n, |row, col| dense[(row - 1) * n + (col - 1)]);

    let mut result = vec![0usize; m];
    for (r, &c) in assigned.iter().enumerate() {
        if c >= n || dense[r * n + c] >= K_BIG_THRESHOLD {
            return None;
        }
        result[r] = columns[c];
    }
    Some(result)
}
