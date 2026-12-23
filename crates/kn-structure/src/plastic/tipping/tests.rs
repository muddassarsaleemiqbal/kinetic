//! Tough members that tip over.

use kn_body::Material;
use kn_math::DVec3;
use kn_units::Meters;

use super::Unheld;
use crate::{Bent, Curve, Ductility, JointLoad, Member, Section};

fn m(x: f64) -> Meters {
    Meters::new(x)
}

fn made(section: Section) -> Member {
    Member { section, material: Material::STEEL }
}

fn ipe() -> Member {
    made(Section::I { depth: m(0.2), width: m(0.1), web: m(0.0056), flange: m(0.0085) })
}

fn free(length: f64) -> Bent {
    Bent { unheld: Some(Unheld { length: m(length), shape: 1.0 }), ..Bent::straight(Ductility::S355) }
}

/// The load that bends it down by `moment`, N·m, and aside by `aside`.
fn load(moment: f64, aside: f64) -> JointLoad {
    JointLoad { force: DVec3::ZERO, moment: DVec3::new(0.0, aside, moment) }
}

/// An IPE 200 six metres long tips at what [`crate::Unbraced`] says, a quarter of its plastic moment, rolled until its weak axis yields under its part of that, and turns about it.
#[test]
fn a_long_beam_rolls_onto_its_weak_axis() {
    let (beam, member) = (free(6.0), ipe());
    let (turned, unbraced) = member.unbraced(&beam.unheld.unwrap()).unwrap();
    let most = unbraced.resistance(Curve::A).value();
    let whole = member.section.plastic_moment(DVec3::Z, 0.0, member.material.yield_strength).value();
    assert!(turned == 0.0 && (most / whole - 0.257).abs() < 0.02, "{most} of {whole}");
    assert!(beam.bends(&member, &load(0.999 * most, 0.0)).unwrap().past < 1.0);
    let tipped = beam.bends(&member, &load(1.001 * most, 0.0)).unwrap();
    assert!((tipped.past - 1.001).abs() < 1e-6, "{tipped:?}");
    let weak = member.section.plastic_moment(DVec3::Y, 0.0, member.material.yield_strength).value();
    assert!((tipped.roll.abs().sin() - weak / most).abs() < 1e-9, "{tipped:?}");
    // About its rolled weak axis, the way the moment turns it, and there its hold is its weak plastic moment.
    assert!((tipped.axis.length() - 1.0).abs() < 1e-12 && tipped.axis.x == 0.0 && tipped.axis.z < 0.0);
    let after = Bent { roll: tipped.roll, ..beam };
    assert!((after.yields_at(&member, tipped.axis, 0.0).value() / weak - 1.0).abs() < 1e-9);
    // Fixed as it lies it yields again under the same moment, not a smaller one.
    let again = |part: f64| after.bends(&member, &load(part * most, 0.0)).unwrap().past;
    assert!(again(0.99) < 1.0 && again(1.01) > 1.0);
    // Pushed a little aside it goes that way.
    for aside in [50.0, -50.0] {
        let b = beam.bends(&member, &load(1.01 * most, aside)).unwrap();
        assert!(b.axis.y * aside < 0.0, "{b:?}");
    }
}

/// Bent about its weak axis, held every metre, or a box: none of them tips.
#[test]
fn one_that_cannot_tip_yields_whole() {
    let member = ipe();
    let whole =
        |member: &Member, axis: DVec3| member.section.plastic_moment(axis, 0.0, member.material.yield_strength).value();
    let flat = free(6.0).bends(&member, &load(0.0, 1.001 * whole(&member, DVec3::Y))).unwrap();
    assert!(flat.roll == 0.0 && (flat.past - 1.001).abs() < 1e-9, "{flat:?}");
    let short = free(1.0).bends(&member, &load(whole(&member, DVec3::Z), 0.0)).unwrap();
    assert!(short.past < 1.12, "{short:?}");
    let square = made(Section::Box { height: m(0.2), width: m(0.2), wall: m(0.008) });
    let boxed = free(6.0).bends(&square, &load(whole(&square, DVec3::Z), 0.0)).unwrap();
    assert!(boxed.roll == 0.0 && boxed.past < 1.01, "{boxed:?}");
}

/// A flat bar on its edge, a channel and an angle tip as well, the narrower the sooner; laid the other way round a bar tips the same.
#[test]
fn others_tip_too() {
    let share = |section: Section, axis: DVec3| {
        let member = made(section);
        let held = member.section.plastic_moment(axis, 0.0, member.material.yield_strength).value();
        free(4.0).yields_at(&member, axis, 0.0).value() / held
    };
    let bar = share(Section::Rectangle { y: m(0.1), z: m(0.01) }, DVec3::Z);
    let laid = share(Section::Rectangle { y: m(0.01), z: m(0.1) }, DVec3::Y);
    let channel =
        share(Section::Channel { depth: m(0.2), width: m(0.075), web: m(0.0085), flange: m(0.0115) }, DVec3::Z);
    let angle = share(Section::Angle { high: m(0.1), wide: m(0.1), wall: m(0.01) }, DVec3::Z);
    assert!((bar - laid).abs() < 1e-12 && bar < 0.35, "{bar} {laid}");
    assert!(channel > bar && channel < 0.7, "{channel}");
    assert!(angle < 1.0 && angle > channel, "{angle}");
}
