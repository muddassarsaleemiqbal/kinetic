//! A kerb struck at a slant.

use super::{Kind, Test, ran};

/// A saloon's left wheels meet an island's kerb at 11°. At 20 km/h its tie rod, good for some 26 kN, holds. At 60 it bends: its front wheels toe out and push
/// against one another with a force that costs fuel and rubber, and the steering wheel stands askew to go straight on.
#[test]
fn a_kerb_bends_a_tie_rod() {
    let [slow, fast] = [20.0, 60.0].map(|kmh| {
        let r = ran(Kind::Sedan, Test::Kerb(kmh / 3.6));
        println!("{kmh} km/h: {:.4?}, {:.2} m off, rolled {:.2}", r.bent.unwrap(), r.off, r.roll);
        r.bent.unwrap()
    });
    assert!(slow.shorter == 0.0 && slow.blow > 1e3 && slow.toe.abs() < 1e-3 && slow.wheel.abs() < 0.02, "{slow:?}");
    assert!(fast.shorter > 1e-3 && fast.toe > 0.01 && fast.fight > 100.0 && fast.wheel.abs() > 0.05, "{fast:?}");
}
