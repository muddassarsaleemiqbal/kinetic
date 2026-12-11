use kn_math::DVec3;

use super::arms::{knuckles, lever};

/// Every knuckle's cylinder turns its hinge on a real lever over its whole stroke, never near its dead centre,
/// where the cylinder lies through the hinge: there the force to hold the arm grows without bound (25 kN·m on a
/// 31 mm lever is 0.8 MN) and the arm's joint rows become nearly dependent. The arms were built with three of
/// their four cylinders 31–57 mm off their hinges and reaching dead centre within 2 mm of their 0.36 m stroke,
/// and the machine blew up at one substep (issue #58). A pin 0.45 m along a segment is meant to work on a lever of
/// a good part of that: at least 0.15 m, retracted and fully out.
#[test]
fn a_knuckle_cylinder_keeps_its_lever_over_its_stroke() {
    for k in knuckles(DVec3::ZERO) {
        let retracted = (k.pins.1 - k.pins.0).length();
        let reach = (k.pins.0 - k.hinge).length() + (k.pins.1 - k.hinge).length();
        assert!(retracted + k.stroke < reach, "the cylinder passes its dead centre within its stroke");
        for length in [retracted, retracted + k.stroke] {
            let arm = lever(&k, length);
            assert!(arm > 0.15, "a knuckle's cylinder works on a {arm:.3} m lever at {length:.3} m long");
        }
    }
}

/// The monster machine, coupled (its hoist rope and chain slings, its jib's and arms' loop joints, its hydraulics
/// on their ports), stepped on one thread and on every core, is bit for bit the same in everything it carries:
/// the world's kept impulses, rope lengths, sleep flags and loop armature, and every network element's state (the
/// determinism audit of 2026-12-11, R1: the gate once compared a box pile's positions only).
#[test]
fn the_coupled_machine_is_the_same_on_one_thread_and_many() {
    let (wide, one) = crate::bench::determinism(crate::Kind::Machine, 1, 1, 6);
    assert_eq!(Some(wide), one);
}
