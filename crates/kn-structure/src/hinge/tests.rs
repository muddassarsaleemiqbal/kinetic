//! STR-02: a plastic hinge on a sharp SHS 100 × 100 × 5 S355 cantilever.

use kn_units::{Meters, NewtonMeters, NewtonMetersPerRadian, Radians};

use super::Hinge;
use crate::Profile;

/// STR-02: from the section, M_y = 20.35 kN·m and M_p = 24.05 kN·m (EN 1993-1-1 §6.2.5); a hinge with E_t/E = 0.02
/// on a 1 m length (k_e = E I / L) is elastic to M_p, and loaded to 1.10 M_p then let go it keeps a plastic turn of
/// 0.10 M_p / H, positive, to 1e-9; driven by its turn the same way it gives the same moment and keeps the same turn.
#[test]
fn str_02_a_hinge_loaded_past_its_plastic_moment_keeps_a_bend() {
    let q = Profile::Box {
        height: Meters::new(0.1),
        width: Meters::new(0.1),
        wall: Meters::new(0.005),
        corner: Meters::new(0.0),
    }
    .properties();
    let (my, mp) = (q.major.elastic.value() * 355e6, q.major.plastic.value() * 355e6);
    assert!((my / 20.35e3 - 1.0).abs() < 5e-3 && (mp / 24.05e3 - 1.0).abs() < 5e-3, "M_y {my}, M_p {mp}");
    let ke = 210e9 * q.major.second_moment.value() / 1.0;
    let mut hinge = Hinge::new(NewtonMetersPerRadian::new(ke), NewtonMeters::new(mp), 0.02);
    assert!(!hinge.yields_at(NewtonMeters::new(0.99 * mp)));
    let elastic = hinge.load(NewtonMeters::new(0.99 * mp));
    assert!(hinge.plastic.value() == 0.0 && elastic.value() > 0.0);
    let loaded = hinge.load(NewtonMeters::new(1.10 * mp));
    let rest = hinge.load(NewtonMeters::new(0.0));
    let h = ke * 0.02 / 0.98;
    let expected = 0.10 * mp / h;
    assert!((rest.value() / expected - 1.0).abs() < 1e-9 && rest.value() > 0.0, "residual {rest:?}, {expected}");
    let mut driven = Hinge::new(NewtonMetersPerRadian::new(ke), NewtonMeters::new(mp), 0.02);
    let m = driven.turn(loaded).value();
    assert!((m / (1.10 * mp) - 1.0).abs() < 1e-9, "moment {m}");
    let back = Radians::new(driven.plastic.value());
    assert!(driven.turn(back).value().abs() < 1e-6 && (driven.plastic.value() / expected - 1.0).abs() < 1e-9);
}
