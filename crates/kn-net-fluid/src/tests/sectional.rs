//! The open-centre sectional valve against the orifice law on each of its paths.

use kn_units::{RadiansPerSecond, Seconds, SquareMeters};

use super::close;
use crate::{HYDRAULIC_OIL, SectionalValve};
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0 / 240.0), omega: RadiansPerSecond::ZERO };
const AREA: f64 = 1e-4;
/// The open-centre passage, larger than the work ports.
const CENTRE: f64 = 2.7e-4;

/// `Cd a √(2 Δp / ρ)`, the turbulent orifice (Merritt, section 3.4), `Cd` = 0.61.
fn orifice(area: f64, dp: f64) -> f64 {
    0.61 * area * libm::sqrt(2.0 * dp / HYDRAULIC_OIL.density.value())
}

fn flows(valve: &SectionalValve, v: [f64; 6]) -> [f64; 6] {
    let (mut f, mut j) = ([0.0; 6], [0.0; 36]);
    valve.eval(&CTX, &v, &mut f, &mut j);
    f
}

/// Centred, the pump's oil threads the open-centre passage, `Cd a √(2Δp/ρ)` at 10 bar from C to N (its own area), and its motor
/// spool vents A (20 bar) and B (5 bar) to the tank gallery through full area; P's lands are shut but for their
/// 0.1 % leak. Tolerance 0.1 % (the orifice's laminar smoothing is 1e-4 at these drops).
#[test]
fn a_centred_section_passes_the_pump_on_and_vents_its_lines() {
    let n = Node::REFERENCE;
    let valve = SectionalValve::new([n; 6], SquareMeters::new(AREA), SquareMeters::new(CENTRE), HYDRAULIC_OIL);
    let f = flows(&valve, [10e5, 0.0, 10e5, 0.0, 20e5, 5e5]);
    let open = AREA * 1.001;
    assert!(close(f[0], orifice(CENTRE * 1.001, 10e5), 1e-3), "C→N {}", f[0]);
    let a_out = orifice(open, 20e5) + orifice(AREA * 1e-3, 10e5);
    assert!(close(f[4], a_out, 1e-3), "out of A {} against {a_out}", f[4]);
    let b_out = orifice(open, 5e5) - orifice(AREA * 1e-3, 5e5);
    assert!(close(f[5], b_out, 1e-3), "out of B {} against {b_out}", f[5]);
}

/// Moved fully to A (in 60 ms, so 15 steps at 240 Hz), its open-centre passage is shut but for its leak, P drives A
/// through full area and B returns to the tank: at P 100 bar, A 50 and B 5, `Cd a √(2Δp/ρ)` at 50 bar into A and at
/// 5 bar out of B. Tolerance 0.1 %.
#[test]
fn a_section_moved_to_a_drives_its_actuator_from_the_gallery() {
    let n = Node::REFERENCE;
    let mut valve = SectionalValve::new([n; 6], SquareMeters::new(AREA), SquareMeters::new(CENTRE), HYDRAULIC_OIL);
    valve.command = 1.0;
    let v = [100e5, 0.0, 100e5, 0.0, 50e5, 5e5];
    for k in 1..=15 {
        valve.commit(&CTX, &v);
        // Its stroke time pinned: 60 ms is 14.4 steps (the round 8 review: any stroke from 56 to 62.5 ms passed).
        if k == 7 {
            assert!(close(valve.spool(), 7.0 / 14.4, 1e-6), "spool at {} after 7 steps", valve.spool());
        }
    }
    assert!(close(valve.spool(), 1.0, 1e-12), "spool at {}", valve.spool());
    let f = flows(&valve, v);
    assert!(close(f[1], -orifice(CENTRE * 1e-3, 100e5), 1e-3), "C→N leak {}", -f[1]);
    let into_a = orifice(AREA * 1.001, 50e5) - orifice(AREA * 1e-3, 50e5);
    assert!(close(-f[4], into_a, 1e-3), "into A {} against {into_a}", -f[4]);
    assert!(close(f[5], orifice(AREA * 1.001, 5e5) - orifice(AREA * 1e-3, 95e5), 1e-3), "out of B {}", f[5]);
}

/// Sized for 150 L/min at 1 bar a section (`SectionalValve::centre_for`), the passage is 2.73e-4 m² (a 19 mm core)
/// and passes that, `Cd a √(2Δp/ρ)`; a bank of seven drops about 7 bar at its rated flow. Tolerance 1.5 %: at 1 bar
/// the orifice's laminar transition (0.2 bar) passes `(1 + 0.2²)^(−1/4)`, 1 % less than the square-root law.
#[test]
fn an_open_centre_passage_sized_for_its_flow_passes_it_at_its_drop() {
    use kn_units::{CubicMetersPerSecond, Pascals};
    let flow = CubicMetersPerSecond::from_liters_per_minute(150.0);
    let centre = SectionalValve::centre_for(flow, Pascals::from_bar(1.0), HYDRAULIC_OIL).value();
    assert!(close(centre, 2.5e-3 / (0.61 * libm::sqrt(2e5 / 870.0)), 1e-9), "{centre} m²");
    let n = Node::REFERENCE;
    let valve = SectionalValve::new([n; 6], SquareMeters::new(AREA), SquareMeters::new(centre), HYDRAULIC_OIL);
    let f = flows(&valve, [1e5, 0.0, 1e5, 0.0, 0.0, 0.0]);
    assert!(close(f[0], flow.value() * 1.001, 1.5e-2), "C→N {} at 1 bar", f[0]);
}

/// The round 9 review's nit 14 (#75): the passage was sized from `√(2Δp/ρ)` unchecked, so a drop given as negative
/// (the pressure read the other way round) gave a NaN area. The orifice law depends on the drop's size alone, so it
/// sizes the same passage either way.
#[test]
fn an_open_centre_passage_sized_for_a_drop_read_either_way_is_the_same() {
    use kn_units::{CubicMetersPerSecond, Pascals};
    let flow = CubicMetersPerSecond::from_liters_per_minute(150.0);
    let ahead = SectionalValve::centre_for(flow, Pascals::from_bar(1.0), HYDRAULIC_OIL).value();
    let back = SectionalValve::centre_for(flow, Pascals::from_bar(-1.0), HYDRAULIC_OIL).value();
    assert!(back.is_finite() && back.to_bits() == ahead.to_bits(), "{back} m² against {ahead} m²");
}
