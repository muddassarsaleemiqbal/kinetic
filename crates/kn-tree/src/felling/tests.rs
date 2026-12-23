//! Felling against hand calculations and what is measured of it.

use kn_units::{Joules, Meters, Radians, Seconds};

use super::{Felling, Goes, Wedge};
use crate::{Saw, Species, Stem};

const DT: Seconds = Seconds::new(1.0 / 240.0);
const UP: Meters = Meters::new(0.3);

/// `species` `thick` at the cut and `tall`, leaning `lean` degrees towards its fall, notched `notch` of its thickness deep.
fn tree(species: Species, [thick, tall]: [f64; 2], lean: f64, notch: f64) -> Felling {
    let foot = thick / (1.0 - UP.value() / tall).powf(0.7);
    let stem = Stem { species, foot: Meters::new(foot), height: Meters::new(tall) };
    Felling::new(stem, UP, Radians::new(lean.to_radians()), [notch * thick, 0.0].map(Meters::new))
}

/// Saws until something happens, the bar sticks or `hinge` is left, m: how it stands.
fn saw(f: &mut Felling, hinge: f64) -> Goes {
    while f.goes() == Goes::Stands && f.kerf.left().value() > hinge {
        if f.saws(&Saw::FORESTER, DT).rate.value() < 2e-4 {
            break;
        }
    }
    f.goes()
}

/// A straight Scots pine 0.35 m thick, a fifth of that notched and an eighth left for its hinge, pulls 490 N m back over it (Lindroos and others 2007, from Ager's
/// tables of forest trees).
#[test]
fn a_straight_tree_leans_back_on_its_cut() {
    let mut f = tree(Species::Pine, [0.35, 16.0], 0.0, 0.2);
    f.kerf.over = Meters::new((1.0 - 0.2 - 0.125) * 0.35);
    let pulls = -f.moment().value();
    // By hand: 850 kg/m³ of 0.25 π 0.35² (15.7 / 2.4) m, 0.3 of the whole stem's 552 kg in its crown, on 0.2375 of 0.35 m.
    let hand = (850.0 * 0.0962 * 15.7 / 2.4 + 0.3 * 552.0) * 9.807 * 0.0831;
    println!("{pulls:.0} N m, by hand {hand:.0}");
    assert!((pulls / hand - 1.0).abs() < 0.02 && (350.0..700.0).contains(&pulls));
}

/// The back cut closes on the bar as the hinge thins, and a wedge lifts the tree over it: 5 kg at 4.4 m/s a blow, as Lindroos and others struck theirs.
#[test]
fn a_tree_that_leans_back_needs_a_wedge() {
    let mut f = tree(Species::Spruce, [0.4, 20.0], -0.5, 0.2);
    let stuck = saw(&mut f, 0.045);
    let (left, back) = (f.kerf.left().value(), -f.moment().value());
    // The wedge a little on, the saw a little on, until its hinge is a tenth of the stem; then only the wedge.
    let mut blows = 0;
    while f.goes() == Goes::Stands && f.strikes(&Wedge::FORESTER, Joules::new(49.1)).value() > 0.0 {
        let _ = saw(&mut f, 0.04);
        blows += 1;
    }
    let turned = f.turned().value().to_degrees();
    println!(
        "{stuck:?} with {left:.3} m left, {back:.0} N m back; {:?} after {blows} blows, turned {turned:.2}°",
        f.goes()
    );
    assert!(stuck == Goes::Stands && left > 0.045 && back > 1_000.0);
    assert!(f.goes() == Goes::Falls && (8..30).contains(&blows) && (1.0..3.0).contains(&turned));
    // One that leans further back is past what a wedge can do.
    let mut f = tree(Species::Spruce, [0.4, 20.0], -2.0, 0.2);
    f.kerf.over = Meters::new(0.28);
    while f.strikes(&Wedge::FORESTER, Joules::new(49.1)).value() > 0.0 {}
    assert!(f.goes() == Goes::Stands);
    // And one that leans past its stump's back goes that way.
    let mut f = tree(Species::Spruce, [0.4, 20.0], -4.0, 0.2);
    f.kerf.over = Meters::new(0.3);
    assert!(f.goes() == Goes::Back);
}

/// By hand for an oak 0.4 m thick at half its thickness: a half round's second moment about its own middle is `0.1098 r⁴`, 1.757e-4 m⁴, and the whole's 1.257e-3.
#[test]
fn a_leaning_tree_splits_up_its_grain() {
    let mut f = tree(Species::Oak, [0.4, 20.0], 10.0, 0.2);
    f.kerf.over = Meters::new(0.2);
    let (weight, over) = f.over(UP);
    let bends = weight * over * 10.0_f64.to_radians().sin();
    let alone = bends - weight * 4.0 * 0.2 / (3.0 * core::f64::consts::PI);
    let hand =
        (alone * alone / 1.757e-4 + weight * weight / 0.0628 - bends * bends / 1.257e-3 - weight * weight / 0.1257)
            / (2.0 * 8.6e9 * 0.4);
    println!("{weight:.0} N {over:.2} m up: {:.0} J/m², by hand {hand:.0}, takes {:.0}", f.frees(UP), f.takes());
    assert!((f.frees(UP) / hand - 1.0).abs() < 0.02);
}

/// Sawn from the back with no notch, a spruce that leans 6° splits up its grain by a man's height and more; so does one that leans 10° with a fifth of it notched. With a third notched, or with a
/// strap left at its back until last, it goes over its hinge as it should. One that leans 2° does with a fifth.
#[test]
fn a_deep_notch_or_a_strap_keeps_it_whole() {
    let goes = |lean, notch| saw(&mut tree(Species::Spruce, [0.4, 20.0], lean, notch), 0.02);
    let up = |goes| if let Goes::Splits(up) = goes { up.value() } else { 0.0 };
    let (none, shallow, deep, slight) = (goes(6.0, 0.0), goes(10.0, 0.2), goes(10.0, 0.33), goes(2.0, 0.2));
    println!("{none:?}, {shallow:?}, {deep:?}, {slight:?}");
    assert!((1.8..5.0).contains(&up(none)) && up(shallow) > 1.8 && deep == Goes::Falls && slight == Goes::Falls);
    let mut f = tree(Species::Spruce, [0.4, 20.0], 10.0, 0.2);
    (f.strap, f.kerf.over) = (Meters::new(0.04), Meters::new(0.04));
    while f.kerf.left().value() > 0.04 {
        let _ = f.saws(&Saw::FORESTER, DT);
        assert!(f.goes() == Goes::Stands);
    }
    f.releases();
    assert!(f.goes() == Goes::Falls);
}
