//! `terrain.md` §8, cases 11 and 21: Culmann's height against hand calculations, to 1e-9 relative.

use kn_units::{Pascals, PascalsPerMeter, Radians};

use super::{culmann_height, tension_crack_depth};

fn deg(d: f64) -> Radians {
    Radians::new(d.to_radians())
}

#[test]
fn culmanns_height_matches_its_hand_calculation() {
    let (c, phi, g) = (Pascals::new(10_000.0), deg(20.0), PascalsPerMeter::new(18_000.0));
    // Vertical: 4 · 10 / 18 · tan 55° = 3.173,662 m; at 60°: 4 · 10 / 18 · sin 60° cos 20° / (1 − cos 40°) = 7.729,841 m.
    let vertical = culmann_height(c, phi, g, deg(90.0)).unwrap().value();
    assert!((vertical - 3.173_662_237_204_698_8).abs() < 1e-9 * 3.17);
    let sixty = culmann_height(c, phi, g, deg(60.0)).unwrap().value();
    assert!((sixty - 7.729_841_154_434_209).abs() < 1e-9 * 7.73);
    // A vertical face stands twice as high as the tension crack is deep.
    assert!((tension_crack_depth(c, phi, g).value() - 1.586_831_118_602_349_4).abs() < 1e-9 * 1.59);
    // A face no steeper than the friction angle stands at any height.
    assert!(culmann_height(c, phi, g, deg(20.0)).is_none());
}
