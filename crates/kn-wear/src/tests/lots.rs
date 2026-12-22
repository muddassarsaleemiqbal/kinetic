//! What the parts of a lot last.

use kn_units::Newtons;

use crate::{Bearing, BearingStage, Lot};

/// The share of a lot's 20,000 parts whose `life` is under `least`.
fn under(least: f64, life: impl Fn(u64) -> f64) -> f64 {
    let count: f64 = (0..20_000).filter(|&part| life(part) < least).map(|_| 1.0).sum();
    count / 20_000.0
}

/// Of a lot's bearings a tenth fail before their rating and half before `(ln 2 / ln (10/9))^(1/1.5)` = 3.51 times it; of
/// its welds 2.3 % before their design curve and half before 2.51 times it; its other parts half before their rated life:
/// each to one part in a hundred of the lot. With no seed all last just that.
#[test]
fn a_lots_parts_spread_by_their_laws() {
    let lot = Lot::of(7);
    let shares = [
        (under(1.0, |p| lot.bearing_life(p)), 0.1),
        (under(3.511, |p| lot.bearing_life(p)), 0.5),
        (under(1.0, |p| lot.weld_life(p)), 0.0228),
        (under(2.512, |p| lot.weld_life(p)), 0.5),
        (under(1.0, |p| lot.life(p)), 0.5),
    ];
    for (share, want) in shares {
        assert!((share - want).abs() < 0.01, "{shares:?}");
    }
    let rated = Lot::RATED;
    assert!([rated.bearing_life(3), rated.weld_life(3), rated.life(3)].iter().all(|&l| l == 1.0));
}

/// An axle's two hub bearings under the same 6 kN: each seizes after its own share of the rating, one well before the
/// other, and after the same turns every time it is run.
#[test]
fn one_wheel_bearing_goes_before_its_twin() {
    let load = Newtons::new(6e3);
    let seizes = |part: u64| {
        let new = Bearing::ball(Newtons::new(40e3), Newtons::new(1.5e3));
        let rated = new.rating_life(load);
        let mut hub = Lot::of(2026).bearing(part, new);
        assert!((hub.rating_life(load) / rated / Lot::of(2026).bearing_life(part) - 1.0).abs() < 1e-9);
        let mut turned = 0.0;
        while hub.stage() != BearingStage::Seized {
            hub.turn(1e6, load, 1.0, 0.0);
            turned += 1e6;
        }
        turned
    };
    let [left, right] = [seizes(1), seizes(2)];
    assert!(f64::max(left, right) > 1.2 * f64::min(left, right), "{left} and {right} turns");
    assert!(left == seizes(1));
}
