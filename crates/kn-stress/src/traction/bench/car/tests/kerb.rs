//! A kerb struck at a slant, and a stone struck square.

use super::super::Struck;
use super::{Kind, Test, ran};

/// A saloon's left wheels meet an island's kerb at 11°. At 20 km/h its tie rod, good for some 26 kN, holds. At 60 it bends: its front wheels toe out and push
/// against one another with a force that costs fuel and rubber, and the steering wheel stands askew to go straight on.
#[test]
fn a_kerb_bends_a_tie_rod() {
    let [slow, fast, ..] = [20.0, 60.0, 80.0, 100.0].map(|kmh| {
        let r = ran(Kind::Sedan, Test::Kerb { speed: kmh / 3.6, struck: Struck::Island });
        println!("{kmh} km/h: {:.4?}, {:.2} m off, rolled {:.2}", r.bent.unwrap(), r.off, r.roll);
        r.bent.unwrap()
    });
    assert!(slow.shorter == 0.0 && slow.blow > 1e3 && slow.toe.abs() < 1e-3 && slow.wheel.abs() < 0.02, "{slow:?}");
    assert!(fast.shorter > 1e-3 && fast.toe > 0.01 && fast.fight > 100.0 && fast.wheel.abs() > 0.05, "{fast:?}");
}

/// The same car's left wheels strike a kerb stone lying flat, 15 cm high. At 30 km/h the lower arm holds what comes through a tyre that is not yet squeezed to its rim. At 50 it has given a
/// degree, at 80 some nine: the wheel stands that much further back, and the tie rod is as it was.
#[test]
fn a_stone_folds_an_arm() {
    let [slow, town, fast] = [30.0, 50.0, 80.0].map(|kmh| {
        let r = ran(Kind::Sedan, Test::Kerb { speed: kmh / 3.6, struck: Struck::Stone });
        println!("{kmh} km/h: {:.4?}, {:.2} m off, rolled {:.2}", r.bent.unwrap(), r.off, r.roll);
        r.bent.unwrap()
    });
    assert!(slow.leans.iter().all(|a| a.abs() < 1e-3) && slow.blow > 2e4, "{slow:?}");
    assert!((0.01..0.05).contains(&town.leans[1]) && town.leans[0].abs() < 0.01, "{town:?}");
    assert!((0.1..0.25).contains(&fast.leans[1]) && fast.shorter == 0.0 && fast.toe.abs() > 5e-3, "{fast:?}");
}
