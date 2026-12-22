//! A freight wagon's rigging against a hand calculation: a 254 mm cylinder (0.050 67 m²) at 3.8 bar against a 1.5 kN
//! return spring nets 17,755 N; levers of 8 over two wheelsets of four blocks put 17,755 N on each block, 1.810 t.

use kn_units::{Kelvin, Meters, MetersPerSecond, Newtons, Pascals, SquareMeters};

use crate::{Lining, Rigging};

pub fn rigging(lining: Lining) -> Rigging {
    Rigging {
        piston: SquareMeters::new(core::f64::consts::PI * 0.254 * 0.254 / 4.0),
        spring: Newtons::new(1_500.0),
        leverage: 8.0,
        blocks: 4,
        wheelsets: 2,
        lining,
        radius: Meters::new(0.46),
    }
}

const COLD: Kelvin = Kelvin::STANDARD_AMBIENT;

fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

/// Cast iron by Karwatzki's formula: 0.3160 at a standstill, a third of it at 100 km/h, so 10,325 N·m and 3,442 N·m on
/// a 0.46 m wheelset; a steady K-block lining at 0.25 gives 8,167 N·m at any speed; under the spring's pressure, 0.296
/// bar, none. Within 1e-3.
#[test]
fn a_rigging_brakes_its_wheelsets_by_its_levers_and_linings() {
    let full = Pascals::new(3.8e5);
    let cast = rigging(Lining::CastIron);
    assert!(close(cast.block_force(full).value(), 17_754.9, 1e-3));
    let still = cast.torque(full, MetersPerSecond::new(0.0), COLD).value();
    assert!(close(still, 10_324.9, 1e-3), "{still} N·m at a standstill");
    let fast = cast.torque(full, MetersPerSecond::new(100.0 / 3.6), COLD).value();
    assert!(close(fast, 3_441.6, 1e-3), "{fast} N·m at 100 km/h");
    let k = rigging(Lining::Steady(0.25));
    for v in [0.0, 10.0, 30.0] {
        assert!(close(k.torque(full, MetersPerSecond::new(v), COLD).value(), 8_167.2, 1e-3));
    }
    assert!(k.torque(Pascals::new(0.29e5), MetersPerSecond::new(10.0), COLD).value() == 0.0);
}

/// Empty, under the weight its valve changes over at, its levers give half; loaded, all.
#[test]
fn a_rigging_changes_over_by_the_weight_it_bears() {
    let (full, valve) = (Pascals::new(3.8e5), (Newtons::new(3.0e5), 0.5));
    let force = |borne: f64| rigging(Lining::CastIron).weighed(Newtons::new(borne), valve).block_force(full).value();
    assert!(close(force(2.2e5), 17_754.9 / 2.0, 1e-3) && close(force(9.0e5), 17_754.9, 1e-3));
}
