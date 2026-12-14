//! Global routing and congestion analysis of a placed netlist.
//!
//! Port of `nnsplace/global_routing.hpp` / `global_routing.cpp`: routes every
//! net of a placed netlist with the physdes global router, reports the total
//! routed wire length, counts the wire crossings on every grid cut segment,
//! derives per-cell x / y / combined congestion maps, and renders SVG figures.

use std::collections::HashSet;
use std::fmt::Write as _;

use netlistx_rs::Netlist;
use physdes::global_router::{GlobalRouter, GlobalRoutingTree};
use physdes::Point;

use crate::placement::{NodeIdx, Placement};

/// One axis-aligned wire run between two lattice points.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RouteRun {
    /// First endpoint column.
    pub x1: i32,
    /// First endpoint row.
    pub y1: i32,
    /// Second endpoint column.
    pub x2: i32,
    /// Second endpoint row.
    pub y2: i32,
}

/// Routing and cut-usage analysis of every net over a placement.
#[derive(Debug, Clone, Default)]
pub struct RoutingAnalysis {
    /// Sum over all nets, in grid units.
    pub total_wirelength: i64,
    /// Horizontal runs of pad nets.
    pub hsegments: Vec<RouteRun>,
    /// Vertical runs of pad nets.
    pub vsegments: Vec<RouteRun>,
    /// Horizontal cut crossings, indexed `[y][c]`.
    pub h: Vec<Vec<i64>>,
    /// Vertical cut crossings, indexed `[x][r]`.
    pub v: Vec<Vec<i64>>,
}

/// Raw per-cell congestion counts derived from a routing analysis.
#[derive(Debug, Clone, Default)]
pub struct CongestionMaps {
    /// Rows `y = 1..=gy`, columns `x = 1..=gx`.
    pub x: Vec<Vec<i64>>,
    /// Rows `y = 1..=gy`, columns `x = 1..=gx`.
    pub y: Vec<Vec<i64>>,
    /// Element-wise maximum of `x` and `y`.
    pub combined: Vec<Vec<i64>>,
    /// Busiest horizontal cut of the x map.
    pub peak_x: i64,
    /// Busiest vertical cut of the y map.
    pub peak_y: i64,
    /// Busiest cut of the combined map.
    pub peak_combined: i64,
}

#[inline]
fn is_pad(netlist: &Netlist, m: usize) -> bool {
    m >= netlist.number_of_modules() - netlist.num_pads
}

fn vertical_first(place: &Placement, src: usize, gx: i32, gy: i32) -> bool {
    let px = place[0][src];
    let py = place[1][src];
    (py == 0 || py == i64::from(gy) + 1) && px != 0 && px != i64::from(gx) + 1
}

/// Increment `maps[line][first..last)` for one axis-aligned run.
///
/// The same body serves the x (horizontal) and y (vertical) directions;
/// callers only choose the map and the transposed index/range.
fn count_run(maps: &mut [Vec<i64>], line_index: i32, start: i32, end: i32) {
    let first = start.min(end) as usize;
    let last = start.max(end) as usize;
    let line = &mut maps[line_index as usize];
    for value in &mut line[first..last] {
        *value += 1;
    }
}

fn add_tree_runs(
    tree: &GlobalRoutingTree<Point<i32, i32>>,
    vertical_first: bool,
    keep_runs: bool,
    analysis: &mut RoutingAnalysis,
) {
    let mut seen: HashSet<(i32, i32, i32, i32)> = HashSet::new();
    for terminal in tree.get_all_terminals() {
        let path = tree.find_path_to_source(&terminal.id);
        for pair in path.windows(2) {
            let a = pair[0];
            let b = pair[1];
            let (x1, y1) = (a.pt.xcoord, a.pt.ycoord);
            let (x2, y2) = (b.pt.xcoord, b.pt.ycoord);
            if !seen.insert((x1, y1, x2, y2)) {
                continue;
            }
            if x1 == x2 {
                count_run(&mut analysis.v, x1, y1, y2);
                if keep_runs {
                    analysis.vsegments.push(RouteRun { x1, y1, x2, y2 });
                }
            } else if y1 == y2 {
                count_run(&mut analysis.h, y1, x1, x2);
                if keep_runs {
                    analysis.hsegments.push(RouteRun { x1, y1, x2, y2 });
                }
            } else if vertical_first {
                count_run(&mut analysis.v, x1, y1, y2);
                count_run(&mut analysis.h, y2, x1, x2);
                if keep_runs {
                    analysis.vsegments.push(RouteRun { x1, y1, x2: x1, y2 });
                    analysis.hsegments.push(RouteRun { x1, y1: y2, x2, y2 });
                }
            } else {
                count_run(&mut analysis.h, y1, x1, x2);
                count_run(&mut analysis.v, x2, y1, y2);
                if keep_runs {
                    analysis.hsegments.push(RouteRun { x1, y1, x2, y2: y1 });
                    analysis.vsegments.push(RouteRun { x1: x2, y1, x2, y2 });
                }
            }
        }
    }
}

/// Route every net of a placed netlist and analyse the cut usage.
pub fn route_all_nets(
    netlist: &Netlist,
    place: &Placement,
    gx: i32,
    gy: i32,
    net_driver: &[Option<NodeIdx>],
) -> RoutingAnalysis {
    let mut analysis = RoutingAnalysis {
        total_wirelength: 0,
        hsegments: Vec::new(),
        vsegments: Vec::new(),
        h: vec![vec![0; (gx + 1) as usize]; (gy + 2) as usize],
        v: vec![vec![0; (gy + 1) as usize]; (gx + 2) as usize],
    };

    let directed = !net_driver.is_empty();

    for net in 0..netlist.number_of_nets() {
        let mut members = netlist.get_net_modules(net);
        members.sort_unstable();
        if members.len() < 2 {
            continue;
        }

        let driver = if directed && net < net_driver.len() {
            net_driver[net]
        } else {
            None
        };

        let (source, draw_run) = if let Some(driver) = driver.filter(|d| members.contains(d)) {
            (driver, is_pad(netlist, driver))
        } else {
            let mut source = members[0];
            let mut has_pad = false;
            for &m in &members {
                if is_pad(netlist, m) {
                    source = m;
                    has_pad = true;
                    break;
                }
            }
            let draw = if directed {
                is_pad(netlist, source)
            } else {
                has_pad
            };
            (source, draw)
        };

        let terminals: Vec<Point<i32, i32>> = members
            .iter()
            .filter(|&&m| m != source)
            .map(|&m| Point::new(place[0][m] as i32, place[1][m] as i32))
            .collect();

        let src = Point::new(place[0][source] as i32, place[1][source] as i32);
        let mut router: GlobalRouter<Point<i32, i32>> = GlobalRouter::new(src, terminals, None);
        if directed {
            router.route_with_constraints(1.0);
        } else {
            router.route_with_steiners();
        }
        let tree = router.get_tree();
        analysis.total_wirelength += i64::from(tree.calculate_total_wirelength());

        add_tree_runs(
            tree,
            vertical_first(place, source, gx, gy),
            draw_run,
            &mut analysis,
        );
    }

    analysis
}

/// Derive the x / y / combined congestion maps from a routing analysis.
pub fn build_congestion_maps(routing: &RoutingAnalysis, gx: i32, gy: i32) -> CongestionMaps {
    let mut maps = CongestionMaps {
        x: vec![Vec::new(); gy as usize],
        y: vec![Vec::new(); gy as usize],
        combined: vec![Vec::new(); gy as usize],
        ..CongestionMaps::default()
    };

    for y in 1..=gy {
        let hrow = &routing.h[y as usize];
        for x in 1..=gx {
            let xval = hrow[(x - 1) as usize].max(hrow[x as usize]);
            let vcol = &routing.v[x as usize];
            let yval = vcol[(y - 1) as usize].max(vcol[y as usize]);
            let row = (y - 1) as usize;
            maps.x[row].push(xval);
            maps.y[row].push(yval);
            maps.combined[row].push(xval.max(yval));
            maps.peak_x = maps.peak_x.max(xval);
            maps.peak_y = maps.peak_y.max(yval);
            maps.peak_combined = maps.peak_combined.max(xval.max(yval));
        }
    }
    maps
}

/// Scale a raw congestion grid so its busiest cut becomes 100.
pub fn congestion_percent(raw: &[Vec<i64>]) -> Vec<Vec<i32>> {
    let peak = raw
        .iter()
        .flat_map(|row| row.iter())
        .copied()
        .max()
        .unwrap_or(0);
    if peak == 0 {
        return raw.iter().map(|row| vec![0; row.len()]).collect::<Vec<_>>();
    }
    raw.iter()
        .map(|row| {
            row.iter()
                .map(|&value| (100.0 * value as f64 / peak as f64).round() as i32)
                .collect()
        })
        .collect()
}

/// Build the routed placement figure for a placed netlist.
pub fn make_routed_placement_svg(
    netlist: &Netlist,
    place: &Placement,
    gx: i32,
    gy: i32,
    routing: &RoutingAnalysis,
    pixel: i32,
) -> String {
    let n = netlist.number_of_modules();
    let num_cells = n - netlist.num_pads;
    let w = (gx + 2) * pixel;
    let h = (gy + 2) * pixel;
    let iw = gx * pixel;
    let ih = gy * pixel;
    let ox = (gx + 1) * pixel;
    let oy = (gy + 1) * pixel;

    let mut svg = String::new();
    let _ = writeln!(
        svg,
        "<svg viewBox=\"0 0 {w} {h}\" xmlns=\"http://www.w3.org/2000/svg\">"
    );
    svg.push_str("  <style type=\"text/css\">\n");
    svg.push_str("    circle.cell { fill: #0062ff; }\n");
    svg.push_str("    circle.iopad { fill: #ec0000; }\n");
    svg.push_str("    line { stroke: #00a200; stroke-width: 4; stroke-opacity: 0.4; }\n");
    svg.push_str("  </style>\n");
    let _ = writeln!(
        svg,
        "  <pattern id=\"pattern-circles\" x=\"0\" y=\"0\" width=\"{pixel}\" height=\"{pixel}\" patternUnits=\"userSpaceOnUse\">"
    );
    svg.push_str("    <circle class=\"cell\" opacity=\"0.2\" cx=\"20\" cy=\"20\" r=\"15\"/>\n");
    svg.push_str("  </pattern>\n");
    let _ = writeln!(
        svg,
        "  <pattern id=\"pattern-io\" x=\"0\" y=\"0\" width=\"{pixel}\" height=\"{pixel}\" patternUnits=\"userSpaceOnUse\">"
    );
    svg.push_str("    <circle class=\"iopad\" opacity=\"0.2\" cx=\"20\" cy=\"20\" r=\"15\"/>\n");
    svg.push_str("  </pattern>\n");
    let _ = writeln!(
        svg,
        "  <rect x=\"{pixel}\" y=\"{pixel}\" width=\"{iw}\" height=\"{ih}\" fill=\"url(#pattern-circles)\"/>"
    );
    let _ = writeln!(
        svg,
        "  <rect x=\"{pixel}\" y=\"0\" width=\"{iw}\" height=\"{pixel}\" fill=\"url(#pattern-io)\"/>"
    );
    let _ = writeln!(
        svg,
        "  <rect x=\"{pixel}\" y=\"{oy}\" width=\"{iw}\" height=\"{pixel}\" fill=\"url(#pattern-io)\"/>"
    );
    let _ = writeln!(
        svg,
        "  <rect x=\"0\" y=\"{pixel}\" width=\"{pixel}\" height=\"{ih}\" fill=\"url(#pattern-io)\"/>"
    );
    let _ = writeln!(
        svg,
        "  <rect x=\"{ox}\" y=\"{pixel}\" width=\"{pixel}\" height=\"{ih}\" fill=\"url(#pattern-io)\"/>"
    );
    svg.push_str("  <defs>\n");
    svg.push_str("    <rect id=\"r1\" width=\"35\" height=\"35\" fill=\"#FF00A7\" opacity=\"0.2\" stroke=\"black\" stroke-width=\"3\"/>\n");
    svg.push_str("    <rect id=\"io\" width=\"35\" height=\"35\" fill=\"#00E7FF\" opacity=\"0.2\" stroke=\"black\" stroke-width=\"3\"/>\n");
    svg.push_str("  </defs>\n");

    for i in 0..n {
        let px = place[0][i] as i32 * pixel;
        let py = place[1][i] as i32 * pixel;
        let href = if i < num_cells { "#r1" } else { "#io" };
        let _ = writeln!(svg, "  <use x=\"{px}\" y=\"{py}\" href=\"{href}\"/>");
    }

    for run in &routing.hsegments {
        let _ = writeln!(
            svg,
            "  <line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\"/>",
            run.x1 * pixel + pixel / 2,
            run.y1 * pixel + pixel / 2,
            run.x2 * pixel + pixel / 2,
            run.y2 * pixel + pixel / 2
        );
    }
    for run in &routing.vsegments {
        let _ = writeln!(
            svg,
            "  <line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\"/>",
            run.x1 * pixel + pixel / 2,
            run.y1 * pixel + pixel / 2,
            run.x2 * pixel + pixel / 2,
            run.y2 * pixel + pixel / 2
        );
    }
    svg.push_str("</svg>\n");
    svg
}

fn congestion_hex(value: i32) -> String {
    let rgb: u32 = if value <= 50 {
        let red = (255.0 * value as f64 / 50.0) as u32;
        (red << 16) | 0xFF00
    } else {
        let green = (255.0 * (100 - value) as f64 / 50.0) as u32;
        0xFF0000 | (green << 8)
    };
    format!("{rgb:06x}")
}

/// Build one congestion heat-map SVG figure.
pub fn make_congestion_map_svg(title: &str, percent: &[Vec<i32>], peak: i64) -> String {
    let rows = percent.len();
    let cols = rows.checked_sub(1).map_or(0, |_| percent[0].len());
    let gy = rows as i32;
    let gx = cols as i32;
    let cell = 40.min(1000 / gx.max(gy).max(1)).max(5);
    let padding = 24;
    let title_height = 70;
    let legend_width = 110;
    let width = cols as i32 * cell + 2 * padding + legend_width;
    let height = rows as i32 * cell + 2 * padding + title_height;
    let show_value = cell >= 26;

    let mut svg = String::new();
    let _ = writeln!(
        svg,
        "<svg width=\"{width}\" height=\"{height}\" xmlns=\"http://www.w3.org/2000/svg\">"
    );
    let _ = writeln!(
        svg,
        "<rect width=\"{width}\" height=\"{height}\" fill=\"#ffffff\"/>"
    );
    let _ = writeln!(
        svg,
        "<text x=\"{padding}\" y=\"34\" font-size=\"22\" font-family=\"Arial\">{title}</text>"
    );
    let _ = writeln!(
        svg,
        "<text x=\"{padding}\" y=\"56\" font-size=\"14\" fill=\"#555555\" font-family=\"Arial\">busiest cut: {peak} wires</text>"
    );
    for (r, row) in percent.iter().enumerate() {
        for (c, &pct) in row.iter().enumerate() {
            let x = padding + c as i32 * cell;
            let y = title_height + padding + r as i32 * cell;
            let _ = writeln!(
                svg,
                "<rect x=\"{x}\" y=\"{y}\" width=\"{cell}\" height=\"{cell}\" fill=\"#{}\" stroke=\"#cccccc\" stroke-width=\"1\"/>",
                congestion_hex(pct)
            );
            if show_value {
                let _ = writeln!(
                    svg,
                    "<text x=\"{}\" y=\"{}\" font-size=\"14\" text-anchor=\"middle\" fill=\"black\" font-family=\"Arial\">{pct}</text>",
                    x + cell / 2,
                    y + cell / 2 + 5
                );
            }
        }
    }

    let legend_x = padding + cols as i32 * cell + 30;
    let legend_y = title_height + padding;
    let bar_height = rows as i32 * cell;
    let _ = writeln!(
        svg,
        "<text x=\"{legend_x}\" y=\"{}\" font-size=\"16\" font-family=\"Arial\">Congestion %</text>",
        legend_y - 10
    );
    svg.push_str("<defs>\n");
    svg.push_str("<linearGradient id=\"grad\" x1=\"0%\" y1=\"100%\" x2=\"0%\" y2=\"0%\">\n");
    svg.push_str("<stop offset=\"0%\" style=\"stop-color:#00ff00\"/>\n");
    svg.push_str("<stop offset=\"50%\" style=\"stop-color:#ffff00\"/>\n");
    svg.push_str("<stop offset=\"100%\" style=\"stop-color:#ff0000\"/>\n");
    svg.push_str("</linearGradient>\n");
    svg.push_str("</defs>\n");
    let _ = writeln!(
        svg,
        "<rect x=\"{legend_x}\" y=\"{legend_y}\" width=\"30\" height=\"{bar_height}\" fill=\"url(#grad)\"/>"
    );
    for label in (0..=100).step_by(25) {
        let ly = legend_y + bar_height - (f64::from(label) / 100.0 * f64::from(bar_height)) as i32;
        let _ = writeln!(
            svg,
            "<text x=\"{}\" y=\"{}\" font-size=\"12\" font-family=\"Arial\">{label}</text>",
            legend_x + 38,
            ly + 5
        );
        let _ = writeln!(
            svg,
            "<line x1=\"{}\" y1=\"{ly}\" x2=\"{legend_x}\" y2=\"{ly}\" stroke=\"black\" stroke-width=\"1\"/>",
            legend_x - 5
        );
    }
    svg.push_str("</svg>\n");
    svg
}
