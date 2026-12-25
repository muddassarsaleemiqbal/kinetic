use kn_units::{Newtons, Radians};

use super::*;
use crate::{Bent, Ductility, Member, Twisted};

fn m(x: f64) -> Meters {
    Meters::new(x)
}

/// IPE 200 without its root fillets, and SHS 100 × 5.
fn ipe() -> Section {
    Section::I { depth: m(0.200), width: m(0.100), web: m(0.0056), flange: m(0.0085) }
}

fn shs() -> Section {
    Section::Box { height: m(0.100), width: m(0.100), wall: m(0.005) }
}

fn load(force: DVec3, moment: DVec3) -> JointLoad {
    JointLoad { force, moment }
}

/// STR-01's load on the world's member: 100 kN along it and 50 kN·m about its strong axis come to N/A + M/W, by hand from the plates
/// (A 27.25 cm², I 1,846 cm⁴, W 184.6 cm³: 36.7 and 270.9 MPa); about its weak axis the same moment is some seven times as hard on it.
#[test]
fn an_i_beam_is_strong_one_way() {
    let steel = Material::STEEL;
    let s = ipe().stress(&load(DVec3::X * -1e5, DVec3::Z * 5e4), &steel);
    let (axial, bending) = (s.axial.value() / 1e6, s.bending.value() / 1e6);
    assert!((axial - 36.70).abs() < 0.05 && (bending - 270.9).abs() < 0.5, "{axial} and {bending} MPa");
    assert!((s.von_mises.value() / 1e6 - axial - bending).abs() < 0.1);
    let weak = ipe().stress(&load(DVec3::ZERO, DVec3::Y * 5e4), &steel).bending.value() / 1e6;
    assert!((6.0..8.0).contains(&(weak / bending)), "{weak} against {bending}");
}

/// STR-08 in the world's terms: 1 kN·m twists an I hard at its flange tips where it is welded, as `Twisted` has it for a long one, and
/// barely troubles a box that weighs less.
#[test]
fn torque_finds_an_open_section() {
    let steel = Material::STEEL;
    let t = 1e3;
    let p = ipe().profile().unwrap().properties();
    let long = Twisted {
        length: m(6.0),
        torsion: p.torsion,
        warping: p.warping,
        sectorial: kn_units::SquareMeters::new(0.25 * 0.1915 * 0.100),
        modulus: steel.youngs_modulus,
        shear_modulus: Pascals::new(steel.youngs_modulus.value() / over_shear(&steel)),
    };
    let warped = long.warping_stress(NewtonMeters::new(t)).value();
    let open = ipe().stress(&load(DVec3::ZERO, DVec3::X * t), &steel);
    let flanges = 1.5 * t / (0.1915 * 0.100 * 0.0085);
    let hand = (warped * warped + 3.0 * flanges * flanges).sqrt();
    println!("{:.1} MPa against {:.1}", open.von_mises.value() / 1e6, hand / 1e6);
    let middle = 3.0_f64.sqrt() * t * 0.0085 / p.torsion.value();
    assert!((open.von_mises.value() / hand.max(middle) - 1.0).abs() < 1e-3);
    let shut = shs().stress(&load(DVec3::ZERO, DVec3::X * t), &steel).von_mises.value();
    assert!((shut / (3.0_f64.sqrt() * t / (2.0 * 0.095 * 0.095 * 0.005)) - 1.0).abs() < 1e-9);
    assert!(open.von_mises.value() > 8.0 * shut, "{open:?} against {shut}");
}

/// Held at both ends an I turns as two cantilevers of half its length set tip to tip do, warping free where they meet.
#[test]
fn held_ends_stiffen_it() {
    let steel = Material::STEEL;
    let p = ipe().profile().unwrap().properties();
    let g = Pascals::new(steel.youngs_modulus.value() / over_shear(&steel));
    for l in [0.5, 2.0, 6.0] {
        let half = Twisted {
            length: m(0.5 * l),
            torsion: p.torsion,
            warping: p.warping,
            sectorial: kn_units::SquareMeters::new(0.0),
            modulus: steel.youngs_modulus,
            shear_modulus: g,
        };
        let turn: Radians = half.twist(NewtonMeters::new(1.0)) * 2.0;
        let k = ipe().twisting_stiffness(m(l), &steel).value();
        assert!((k * turn.value() - 1.0).abs() < 1e-9, "{l} m: {k}");
    }
    let plain = |l: f64| g.value() * p.torsion.value() / l;
    assert!(ipe().twisting_stiffness(m(0.5), &steel).value() > 20.0 * plain(0.5));
    assert!((shs().twisting_stiffness(m(2.0), &steel).value() / plain(2.0)).is_finite());
}

/// What it yields at whole: `W_pl f_y` about each axis, 209 cm³ and 43 cm³ from the plates; with half its axial strength on it an I keeps
/// `(1 − n) / (1 − a/2)` about its strong axis and all but a trace about its weak one; and a thin box's wall ripples before it yields.
#[test]
fn it_yields_as_eurocode_has_it() {
    let fy = Pascals::new(355e6);
    let at = |s: Section, axis: DVec3, n: f64| {
        s.plastic_moment(axis, n * s.area().value() * fy.value(), fy).value() / fy.value()
    };
    let strong = 0.100 * 0.0085 * 0.1915 + 0.0056 * 0.183 * 0.183 / 4.0;
    let weak = 0.5 * 0.0085 * 0.01 + 0.183 * 0.0056 * 0.0056 / 4.0;
    let (z, y) = (at(ipe(), DVec3::Z, 0.0), at(ipe(), DVec3::Y, 0.0));
    assert!((z / strong - 1.0).abs() < 1e-6 && (y / weak - 1.0).abs() < 1e-6, "{z} {y} for {strong} {weak}");
    let a = 1.0 - 2.0 * 0.100 * 0.0085 / ipe().area().value();
    assert!((at(ipe(), DVec3::Z, 0.5) / strong - 0.5 / (1.0 - 0.5 * a)).abs() < 1e-6);
    assert!(at(ipe(), DVec3::Y, 0.5) / weak > 0.95);
    let slant = at(ipe(), DVec3::new(0.0, 1.0, 1.0).normalize(), 0.0);
    assert!(slant > y && slant < z);
    let thin = Section::Box { height: m(0.200), width: m(0.200), wall: m(0.002) };
    let whole = thin.plastic_moduli()[1];
    assert!(
        at(thin, DVec3::Z, 0.0) < 0.6 * whole
            && (at(shs(), DVec3::Z, 0.0) / shs().plastic_moduli()[1] - 1.0).abs() < 1e-6
    );
}

/// A tough one turns on its hinge at that moment, in the axis it is bent about.
#[test]
fn a_tough_i_beam_bends_before_it_breaks() {
    let member = Member { section: ipe(), material: Material::STEEL };
    let bent = Bent::straight(Ductility::S355);
    let holds = member.section.plastic_moment(DVec3::Z, 0.0, member.material.yield_strength).value();
    assert!(bent.yielding(&member, &load(DVec3::ZERO, DVec3::Z * 0.99 * holds)).is_none());
    let axis = bent.yielding(&member, &load(DVec3::ZERO, DVec3::Z * 1.01 * holds)).unwrap();
    assert!((axis + DVec3::Z).length() < 1e-12, "{axis:?}");
    assert!(
        member
            .section
            .profile()
            .unwrap()
            .properties()
            .fibre_stress(Newtons::new(0.0), NewtonMeters::new(holds), NewtonMeters::new(0.0))
            .value()
            > member.material.yield_strength.value()
    );
}
