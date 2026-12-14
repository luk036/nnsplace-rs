//! Node-link JSON netlist readers (undirected and direction-aware).
//!
//! The Python test fixtures (e.g. `testcases/p1.json`) store edges under the
//! `"edges"` key. `netlistx`'s `read_node_link_json` accepts both `"links"`
//! and `"edges"`, so this module reuses it and additionally exposes the
//! per-net driver attribute used by the direction-aware placer.

use std::path::Path;

use netlistx_rs::Netlist;

/// Alias matching the C++ `SimpleNetlist`.
pub type SimpleNetlist = Netlist;

/// A netlist plus the driver module of every net (direction aware).
#[derive(Debug, Clone)]
pub struct DirectedNetlist {
    /// The parsed netlist.
    pub netlist: SimpleNetlist,
    /// Per-net optional driver module id, indexed by net position.
    pub net_driver: Vec<Option<usize>>,
}

fn id_as_usize(value: &serde_json::Value) -> Option<usize> {
    value
        .as_u64()
        .map(|id| id as usize)
        .or_else(|| value.as_str().and_then(|text| text.parse().ok()))
}

/// Read a node-link JSON netlist whose edges are under `"edges"`.
///
/// Pads (`num_pads` trailing modules) are given weight zero, matching the
/// Python fixtures and the C++ `SimpleNetlist` construction.
pub fn read_json_edges<P: AsRef<Path>>(path: P) -> Result<SimpleNetlist, String> {
    let mut netlist = netlistx_rs::read_node_link_json(path).map_err(|err| err.to_string())?;
    let num_modules = netlist.num_modules;
    let num_pads = netlist.num_pads.min(num_modules);
    for v in num_modules - num_pads..num_modules {
        netlist.set_module_weight(v, 0);
    }
    Ok(netlist)
}

/// Read a directed node-link JSON netlist (`"edges"` + net drivers).
pub fn read_directed_json_edges<P: AsRef<Path>>(path: P) -> Result<DirectedNetlist, String> {
    let netlist = read_json_edges(&path)?;
    let text = std::fs::read_to_string(path).map_err(|err| err.to_string())?;
    let data: serde_json::Value = serde_json::from_str(&text).map_err(|err| err.to_string())?;

    let num_modules = netlist.num_modules;
    let num_nets = netlist.num_nets;
    let mut net_driver = vec![None; num_nets];
    if let Some(nodes) = data.get("nodes").and_then(|value| value.as_array()) {
        for node in nodes {
            let Some(driver) = node.get("driver").and_then(|value| value.as_u64()) else {
                continue;
            };
            let Some(id) = node.get("id").and_then(id_as_usize) else {
                continue;
            };
            if id < num_modules {
                continue;
            }
            let net_index = id - num_modules;
            if net_index < num_nets {
                net_driver[net_index] = Some(driver as usize);
            }
        }
    }
    Ok(DirectedNetlist {
        netlist,
        net_driver,
    })
}
