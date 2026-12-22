use kn_body::Material;
use kn_units::Meters;

use super::*;

const BAR: Section = Section::Rectangle { y: Meters::new(0.08), z: Meters::new(0.05) };

fn member(section: Section) -> Member {
    Member { section, material: Material::STEEL }
}

/// The shape factors (Gere and Goodno, section 6.10): the plastic moment over the moment of first yield is 1.5 for a
/// rectangle, `16 / 3π` for a round bar and near `4 / π` for a thin tube; about both a square's axes at once it is the
/// interaction curve's own 45° point.
#[test]
fn a_sections_plastic_moment_is_its_shape_factor_past_first_yield() {
    let first = |s: &Section, c: f64| s.second_moments()[0].value() / c * 355e6;
    let d = Meters::new(0.1);
    let tube = Section::Tube { outer_diameter: d, wall: Meters::new(0.0005) };
    let pi = core::f64::consts::PI;
    for (s, c, factor, within) in [
        (BAR, 0.025, 1.5, 1e-12),
        (Section::Round { diameter: d }, 0.05, 16.0 / (3.0 * pi), 1e-12),
        (tube, 0.05, 4.0 / pi, 0.01),
    ] {
        let got = s.plastic_moment(DVec3::Y, 0.0, Material::STEEL.yield_strength).value() / first(&s, c);
        assert!((got / factor - 1.0).abs() < within, "{s:?}: {got} against {factor}");
    }
    let square = Section::Rectangle { y: d, z: d };
    let along = square.plastic_moment(DVec3::Y, 0.0, Material::STEEL.yield_strength).value();
    let corner = square.plastic_moment(DVec3::new(0.0, 1.0, 1.0), 0.0, Material::STEEL.yield_strength).value();
    let hand = 2f64.sqrt() * 2f64.powf(-1.0 / 1.66);
    assert!((corner / along - hand).abs() < 1e-12, "{} against {hand}", corner / along);
}

/// An axial force takes its share: none is left at the force that yields the whole section, three quarters at half.
#[test]
fn an_axial_force_leaves_less_to_bend_with() {
    let full = BAR.area().value() * 355e6;
    let at = |n: f64| BAR.plastic_moment(DVec3::Z, n * full, Material::STEEL.yield_strength).value();
    assert!((at(0.5) / at(0.0) - 0.75).abs() < 1e-12);
    assert!(at(1.0).abs() < 1e-9 * at(0.0) && at(-0.5) == at(0.5));
}

/// Bent one way a member hardens that way from `W_pl f_y` to `W_pl f_u` at its rupture, and yields back sooner by as much.
#[test]
fn a_bent_member_is_stronger_that_way_and_weaker_back() {
    let m = member(BAR);
    let mut b = Bent::straight(Ductility::S355);
    let fresh = b.yields_at(&m, DVec3::Z, 0.0).value();
    b.turn = DVec3::Z * 0.1;
    let (on, back) = (b.yields_at(&m, DVec3::Z, 0.0).value(), b.yields_at(&m, DVec3::NEG_Z, 0.0).value());
    let half = 0.5 * (470.0 / 355.0 - 1.0) * fresh;
    assert!((on - fresh - half).abs() < 1e-6 * fresh && (fresh - back - half).abs() < 1e-6 * fresh, "{on} {back}");
    assert!(!b.ruptured());
    b.turn *= 2.0;
    assert!(b.ruptured() && (b.yields_at(&m, DVec3::Z, 0.0).value() / fresh - 470.0 / 355.0).abs() < 1e-12);
    let load = |moment: f64| JointLoad { force: DVec3::ZERO, moment: DVec3::Z * moment };
    let straight = Bent::straight(Ductility::S355);
    // Held by a moment about +z, it turns about −z.
    assert_eq!(straight.yielding(&m, &load(1.01 * fresh)), Some(DVec3::NEG_Z));
    assert_eq!(straight.yielding(&m, &load(-0.99 * fresh)), None);
}

/// Past yield the outer fibre carries what it has hardened to, not the elastic reading: 355 MPa fresh, 470 at rupture.
#[test]
fn a_yielded_members_outer_fibre_carries_its_own_strength() {
    let m = member(BAR);
    let mut b = Bent::straight(Ductility::S355);
    let load = JointLoad { force: DVec3::ZERO, moment: DVec3::Z * b.yields_at(&m, DVec3::Z, 0.0).value() };
    let mpa = |b: &Bent| b.stress(&m, &load).bending.value() / 1e6;
    assert!((mpa(&b) - 355.0).abs() < 1e-9, "{}", mpa(&b));
    b.turn = DVec3::Z * 0.2;
    assert!((mpa(&b) - 470.0).abs() < 1e-9, "{}", mpa(&b));
}
