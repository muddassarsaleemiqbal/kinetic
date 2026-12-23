//! What scene M5 costs in this crate's arithmetic (`machines.md` §5.2: machines ≤ 0.5 ms a frame on average). The
//! scene holds 100 cell-by-cell 96S packs with their BMS and cooling, 100 six-cell lead-acid cold-crank rigs at
//! −18 °C, and 20 half-full 95 m³ rail tank wagons braking. Each is timed here a 240 Hz step, and the frame's wall
//! time is four steps' work over `consistency.md` §3.1's 4.0 P-units. The figures are printed, not gated: they belong
//! to this machine and the speed work is held for the end. The packs' networks and ports (`kn-net-dc`, the network
//! row's) are not counted here.

use std::hint::black_box;
use std::time::Instant;

use kn_math::DVec3;
use kn_units::{Amps, CubicMeters, JoulesPerKelvin, Kelvin, Seconds, WattsPerKelvin};

use crate::cell::Chemistry;
use crate::lead_acid::cranking_cell;
use crate::lithium::cell;
use crate::pack::{Bms, Pack, Thermal};
use crate::tank::{Shape, Tank, TankSpec};

const DT: f64 = 1.0 / 240.0;

/// The nanoseconds one call of `f` takes, over `n` calls.
fn time(n: u32, f: &mut dyn FnMut(u32) -> f64) -> f64 {
    let start = Instant::now();
    let mut sink = 0.0;
    for i in 0..n {
        sink += f(i);
    }
    black_box(sink);
    start.elapsed().as_secs_f64() / f64::from(n) * 1e9
}

#[test]
fn m5_storage_cost_a_step() {
    let cooling = |t: f64| Thermal {
        heat_capacity: JoulesPerKelvin::new(1000.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(2.0),
        coolant: Kelvin::new(t).unwrap(),
    };
    let mut ev = Pack::new(cell(Chemistry::Nmc, 60.0), 96, cooling(298.15)).with_bms(Bms::new(
        (2.8, 4.2),
        600.0,
        273.15 + 60.0,
        273.15,
    ));
    ev.spread(7, 0.02, 0.05);
    if let Some(b) = ev.bms_mut() {
        b.close();
    }
    let pack = time(2400, &mut |i| {
        let amps = if i % 480 < 240 { 120.0 } else { -60.0 };
        ev.advance(Amps::new(black_box(amps)), Seconds::new(DT)).value()
    });
    let spec = cranking_cell(
        kn_units::Coulombs::from_amp_hours(70.0),
        1.25,
        Amps::new(640.0),
        crate::lead_acid::cell_heat(kn_units::Kilograms::new(18.0)),
    )
    .unwrap_or_else(|| {
        crate::lead_acid::cell(kn_units::Coulombs::from_amp_hours(70.0), 1.25, kn_units::Ohms::new(1e-3)).unwrap()
    });
    let mut crank = Pack::new(spec, 6, cooling(273.15 - 18.0));
    let lead = time(2400, &mut |_| crank.advance(Amps::new(black_box(300.0)), Seconds::new(DT)).value());
    let mut wagon = Tank::new(
        TankSpec {
            shape: Shape::Box,
            walls: 0,
            size: DVec3::new(14.0, 2.6, 2.6),
            density: 840.0,
            baffles: 3,
            pickup: DVec3::new(6.5, -1.25, 0.0),
        },
        CubicMeters::new(0.5 * 14.0 * 2.6 * 2.6),
    );
    let tank = time(2400, &mut |i| {
        let f = DVec3::new(-1.5 * f64::from(i % 2), 9.81, 0.0);
        wagon.advance(black_box(f), DT).push[0].0.x + wagon.pickup_depth()
    });
    // Where a pack's cell goes: its electrochemistry alone, and its three runaway reactions alone.
    let nmc = cell(Chemistry::Nmc, 60.0);
    let mut one = crate::cell::Cell::new(&nmc, 298.15);
    one.set_state_of_charge(&nmc, 0.6);
    let chemistry =
        time(240_000, &mut |i| one.advance(&nmc, black_box(if i % 2 == 0 { 50.0 } else { -50.0 }), DT).terminal);
    let (mut reactants, burning) = (crate::lithium::Reactants::default(), crate::lithium::reactions(Chemistry::Nmc));
    let reactions = time(240_000, &mut |_| reactants.advance(burning, (60.0, 0.6), (black_box(298.15), 0.0), DT).0);
    let step = 100.0 * pack + 100.0 * lead + 20.0 * tank;
    let wall = 4.0 * step / 4.0 / 1e6;
    println!(
        "M5 storage a 240 Hz step: 96S pack {:.1} µs ({:.0} ns a cell), 6-cell crank {:.2} µs, wagon {:.2} µs; \
         {:.2} ms of CPU a step, {wall:.2} ms wall a frame (budget 0.5); a cell's chemistry {chemistry:.0} ns, its \
         reactions {reactions:.0} ns",
        pack / 1e3,
        pack / 96.0,
        lead / 1e3,
        tank / 1e3,
        step / 1e6
    );
}
