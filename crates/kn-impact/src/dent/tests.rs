//! IMP-03 and IMP-04 by hand.

use kn_units::{Joules, Meters, Newtons, Pascals};

use super::{Character, Panel, Punch};

/// A DC04-like steel skin of thickness `t`, m: f_y 210 MPa, f_u 330 MPa, ε_f 0.25, no crease, 0.3 m to its
/// stiffeners.
fn skin(t: f64) -> Panel {
    Panel {
        thickness: Meters::new(t),
        yield_strength: Pascals::new(210e6),
        ultimate: Pascals::new(330e6),
        ductility: 0.25,
        crease: 0.0,
        reach: Meters::new(0.3),
        character: Character::Ductile,
    }
}

/// IMP-03: 100 J into a clamped steel skin by the yield-line and membrane quadratic: 25.0 mm at 0.7 mm and 17.0 mm
/// at 1.4 mm (ratio 0.68; with f_y 210 MPa and no crease), within 1 %; struck twice with 50 J each it reaches the
/// same depth to 1e-9. A 2.5 mm CFRP panel takes no permanent dent and splinters.
#[test]
fn imp_03_a_skin_dents_by_its_thickness() {
    let thin = skin(0.0007).strike(Meters::new(0.0), Joules::new(100.0));
    let thick = skin(0.0014).strike(Meters::new(0.0), Joules::new(100.0));
    assert!((thin.depth.value() / 0.025 - 1.0).abs() < 0.01, "0.7 mm: {:?}", thin.depth);
    assert!((thick.depth.value() / 0.017 - 1.0).abs() < 0.01, "1.4 mm: {:?}", thick.depth);
    assert!((thick.depth.value() / thin.depth.value() / 0.68 - 1.0).abs() < 0.01);
    assert!(!thin.torn && !thick.torn);
    let half = skin(0.0007).strike(Meters::new(0.0), Joules::new(50.0));
    let twice = skin(0.0007).strike(half.depth, Joules::new(50.0));
    assert!((twice.depth.value() - thin.depth.value()).abs() < 1e-9, "{:?} against {:?}", twice.depth, thin.depth);
    let carbon = Panel {
        thickness: Meters::new(0.0025),
        yield_strength: Pascals::new(600e6),
        ultimate: Pascals::new(600e6),
        ductility: 0.015,
        crease: 0.0,
        reach: Meters::new(0.03),
        character: Character::Brittle,
    };
    let struck = carbon.strike(Meters::new(0.0), Joules::new(100.0));
    assert!(struck.splintered && struck.depth.value() == 0.0, "{struck:?}");
}

/// IMP-04: a 20 mm punch on a 4 mm 5083 aluminium hull plate (f_u 310 MPa) shears a plug at π d t f_u / √3 = 45.0 kN:
/// 20 kN opens no hole, 80 kN opens the plug's 314 mm².
#[test]
fn imp_04_a_punch_holes_a_hull_past_its_shear_plug() {
    let plate = Panel {
        thickness: Meters::new(0.004),
        yield_strength: Pascals::new(215e6),
        ultimate: Pascals::new(310e6),
        ductility: 0.14,
        crease: 0.0,
        reach: Meters::new(0.3),
        character: Character::Ductile,
    };
    let punch = Punch { diameter: Meters::new(0.02) };
    assert!((plate.tearing_force(punch).value() / 44.99e3 - 1.0).abs() < 1e-3, "{:?}", plate.tearing_force(punch));
    assert!(plate.hole(punch, Newtons::new(20e3)).value() == 0.0);
    let hole = plate.hole(punch, Newtons::new(80e3)).value();
    assert!((hole / 314.16e-6 - 1.0).abs() < 1e-3, "{hole}");
}
