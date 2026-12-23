//! What channels, angles and hats are worth as members.

use kn_body::Material;
use kn_math::DVec3;
use kn_units::Meters;

use crate::{JointLoad, Section};

fn m(x: f64) -> Meters {
    Meters::new(x)
}

/// A rolled channel 200 mm deep: UPN 200's depth, width, web and flange.
fn channel() -> Section {
    Section::Channel { depth: m(0.2), width: m(0.075), web: m(0.0085), flange: m(0.0115) }
}

/// A 100 by 100 by 10 mm angle.
fn angle() -> Section {
    Section::Angle { high: m(0.1), wide: m(0.1), wall: m(0.01) }
}

fn load(force: DVec3, moment: DVec3) -> JointLoad {
    JointLoad { force, moment }
}

/// The areas and second moments of the plates by hand.
#[test]
fn they_are_worth_their_plates() {
    let c = channel();
    let area = 2.0 * 0.07075 * 0.0115 + 0.1885 * 0.0085;
    assert!((c.area().value() / area - 1.0).abs() < 1e-9, "{}", c.area().value());
    let [weak, strong] = c.second_moments().map(|i| i.value());
    assert!(strong / weak > 10.0 && strong > 1.8e-5 && strong < 2.1e-5, "{strong} {weak}");
    let l = angle();
    assert!((l.area().value() / (2.0 * 0.095 * 0.01) - 1.0).abs() < 1e-9);
    // About an axis along a leg: 177 cm⁴ (EN 10056-1's L 100 × 100 × 10 with its root).
    assert!(l.second_moments().iter().all(|i| (i.value() / 1.77e-6 - 1.0).abs() < 0.03), "{:?}", l.second_moments());
}

/// A push down through a channel's centroid misses its shear centre, so it twists it; through a box it does not.
#[test]
fn a_channel_loaded_on_its_middle_twists() {
    let steel = Material::STEEL;
    let down = load(DVec3::new(0.0, -20.0e3, 0.0), DVec3::ZERO);
    let twisted = channel().stress(&down, &steel).torsion.value();
    // `T = V (e + back)`; far from the end St Venant's shear, `T t / I_t`.
    assert!(twisted > 10.0e6, "{twisted}");
    let boxed = Section::Box { height: m(0.2), width: m(0.075), wall: m(0.0085) };
    assert!(boxed.stress(&down, &steel).torsion.value() == 0.0);
    // A hat's lies in its plane of symmetry: pushed that way it does not twist.
    let hat = Section::Hat { depth: m(0.06), crown: m(0.05), lip: m(0.02), wall: m(0.0015) };
    assert!(hat.stress(&down, &steel).torsion.value() < 1e-3);
}

/// An angle bent about a line along its leg is bent about both its own axes, and yields well under what its second moment there says.
#[test]
fn an_angle_yields_about_its_own_axes() {
    let steel = Material::STEEL;
    let l = angle();
    let along = l.plastic_moment(DVec3::Z, 0.0, steel.yield_strength).value();
    let strong = l.plastic_moment(DVec3::new(0.0, 1.0, -1.0).normalize(), 0.0, steel.yield_strength).value();
    let weak = l.plastic_moment(DVec3::new(0.0, 1.0, 1.0).normalize(), 0.0, steel.yield_strength).value();
    assert!(strong.max(weak) > 1.8 * strong.min(weak), "{strong} {weak}");
    assert!(along < strong.max(weak) && along > 0.5 * strong.min(weak), "{along}");
    let bent = l.stress(&load(DVec3::ZERO, DVec3::new(0.0, 0.0, along)), &steel);
    assert!(bent.yielded, "{bent:?}");
}

/// Sheet so thin that it ripples does not reach its plastic moment; a rolled channel does.
#[test]
fn thin_sheet_ripples_first() {
    let steel = Material::STEEL;
    let f = steel.yield_strength;
    assert!(channel().ripples(f) == 1.0 && angle().ripples(f) == 1.0);
    let sheet = Section::Channel { depth: m(0.2), width: m(0.075), web: m(0.0015), flange: m(0.0015) };
    assert!(sheet.ripples(f) < 0.6, "{}", sheet.ripples(f));
}

/// Pulled at its whole strength it has no moment left.
#[test]
fn a_pull_takes_the_moment() {
    let steel = Material::STEEL;
    let f = steel.yield_strength;
    let whole = channel().area().value() * f.value();
    let at = |n: f64| channel().plastic_moment(DVec3::Z, n * whole, f).value();
    assert!((at(0.5) / at(0.0) - 0.5).abs() < 1e-9 && at(1.0).abs() < 1e-6 * at(0.0));
}
