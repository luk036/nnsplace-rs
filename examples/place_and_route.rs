//! Place `testcases/p1.json` and emit the routed-placement and congestion SVGs.

use nnsplace::{
    build_congestion_maps, congestion_percent, make_congestion_map_svg, make_routed_placement_svg,
    read_json_edges, route_all_nets, NnsConfig, NnsPlacer, Placement,
};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let netlist = read_json_edges("testcases/p1.json")?;
    let n = netlist.number_of_modules();

    let mut placer = NnsPlacer::new(&netlist, NnsConfig::new(32, 32, 40, 40)?, &[]);
    let mut place: Placement = [vec![0; n], vec![0; n]];
    placer.init_placement(&mut place, 831);
    placer.io_assign(&mut place);
    let (iters, worst) = placer.run(&mut place, 2000);
    println!("optimised in {iters} rounds; worst wire length {worst}");

    let routing = route_all_nets(&netlist, &place, 32, 32, &[]);
    println!("routed wire length {}", routing.total_wirelength);
    std::fs::write(
        "routed_placement.svg",
        make_routed_placement_svg(&netlist, &place, 32, 32, &routing, 40),
    )?;

    let maps = build_congestion_maps(&routing, 32, 32);
    let percent = congestion_percent(&maps.combined);
    std::fs::write(
        "congestion.svg",
        make_congestion_map_svg("Congestion (32x32)", &percent, maps.peak_combined),
    )?;
    Ok(())
}
