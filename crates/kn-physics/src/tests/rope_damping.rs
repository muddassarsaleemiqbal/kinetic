//! A rope's damper reads its span's true rate of stretch, whichever solver moves its ends (#104): a drum turning
//! against a made-fast end, and a load hung at rest over a fixed sheave.

use super::rope_limits::{block, fixed, rate, two_block_rig, winch, wound};
use super::sixtieth;
use kn_math::DVec3;
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Seconds};

use crate::{Anchor, Drive, Grip, RopeDesc, Sense, Sheave, World};

/// The ropes' `E A` (as `rope_limits.rs`).
const EA: f64 = 7.3e7;

/// A winch drum held at 0.01 rad/s by a stiff drive winds in a rope made fast 5 m under it, laid slack by nothing:
/// the span stretches at the drum's rate `u = r ω`, and a Kelvin-Voigt rope's tension at a steady rate of stretch is
/// `k u (t + τ)` (`k = E A / L₀`, `τ` its retardation; Flügge, *Viscoelasticity*, 2nd ed., 1975, chapter 1), a third
/// of it its damper's at 0.1 s with `τ` = 50 ms; the drum starts from rest and its drive takes it to `ω` over the first
/// substep `h`, so the stretch is `u (t − h / 2)`. The drum is a tree the general solver integrates to its free
/// motion's end before the rope's row is built, so its turn over the free motion is part of the stretch the damper
/// reads: read from that end, the damper saw no stretch and the tension was half what it should be. Tolerance 0.1 %.
#[test]
fn a_damped_rope_wound_against_a_fixed_end_pulls_at_its_rate_of_stretch() {
    let mut w = World::default();
    let drum_at = DVec3::new(0.0, 10.0, 0.0);
    let (drum, hinge, r) = winch(&mut w, drum_at);
    let fall = 5.0;
    let end = fixed(&mut w, drum_at + DVec3::new(r, -fall, 0.0));
    let tau = 0.05;
    let rope = w.add_rope(&wound(drum, 30.0, end, 0.0, 0.0, tau)).unwrap();
    let omega = 0.01;
    let damping = 1e10;
    w.set_joint_drive(
        hinge,
        Drive::Torque {
            torque: NewtonMeters::new(damping * omega),
            damping: NewtonMeterSecondsPerRadian::new(damping),
        },
    );
    let free = w.rope_free_length(rope, 0).unwrap().value();
    let k = EA / free;
    let u = r * omega;
    let h = w.settings().step.value();
    let mut worst: f64 = 0.0;
    for n in 1..=12 {
        sixtieth(&mut w);
        let t = f64::from(n) / 60.0;
        if n >= 3 {
            let expected = k * u * (t - 0.5 * h + tau);
            let tension = w.rope_tension(rope, 0).unwrap().value();
            worst = worst.max((tension / expected - 1.0).abs());
        }
    }
    assert!(worst < 1e-3, "the rope's tension was off its Kelvin-Voigt value by {worst} of it");
    assert_eq!(w.faults(), 0);
}

/// A 5 t load hung at rest 4 m under a fixed sheave, its rope made fast level with the sheave's top and damped hard
/// (`τ` = 50 ms): at rest its damper carries nothing and its spring the whole weight, so the span stretches by
/// `m g L₀ / (E A)`. The load is a lone body the packed solver moves by its free motion's drift beyond `h v`; read on
/// its end velocity alone, the damper took `c g h / 2` of the weight and the rope stretched short of it. Averaged
/// over the last of three seconds; tolerance 0.5 %.
#[test]
fn a_damped_rope_holding_a_load_at_rest_stretches_by_its_weight() {
    let mut w = World::default();
    let g = w.settings().g().value();
    let centre = DVec3::new(0.0, 8.0, 0.0);
    let radius = 0.45 + 0.02;
    let anchor = fixed(&mut w, centre + DVec3::new(-2.0, radius, 0.0));
    let wheel = fixed(&mut w, centre);
    let kg = 5000.0;
    let load = block(&mut w, centre + DVec3::new(radius, -4.0, 0.0), kg);
    let rim = Sheave {
        centre: DVec3::ZERO,
        axis: DVec3::Z,
        radius: Meters::new(radius),
        sense: Sense::Negative,
        grip: Grip::Turns,
        turns: 0,
    };
    let desc = RopeDesc {
        start: (anchor, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![(wheel, rim)],
        end: (load, DVec3::ZERO),
        diameter: Meters::new(0.04),
        mass: kn_units::KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(EA),
        retardation: Seconds::new(0.05),
        tension: Newtons::new(kg * g),
    };
    let rope = w.add_rope(&desc).unwrap();
    let span = w.rope_spans(rope) - 1;
    let (mut stretch, mut expected) = (0.0, 0.0);
    for n in 0..180 {
        sixtieth(&mut w);
        if n >= 120 {
            let free = w.rope_free_length(rope, span).unwrap().value();
            stretch += (w.rope_span_length(rope, span).unwrap().value() - free) / 60.0;
            expected += kg * g * free / EA / 60.0;
        }
    }
    assert!((stretch / expected - 1.0).abs() < 5e-3, "the rope stretched {stretch} m against {expected} m");
    assert_eq!(w.faults(), 0);
}

/// A rope straight from the middle of one body to the middle of another, damped as the one above.
pub(super) fn straight(from: crate::BodyId, to: crate::BodyId, tension: f64) -> RopeDesc {
    RopeDesc {
        start: (from, Anchor::Point(DVec3::ZERO)),
        sheaves: Vec::new(),
        end: (to, DVec3::ZERO),
        diameter: Meters::new(0.04),
        mass: kn_units::KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(EA),
        retardation: Seconds::new(0.05),
        tension: Newtons::new(tension),
    }
}

/// The same load on a rope with no wheel, 4 m from a fixed point straight to it, by itself in its world: the packed solver
/// takes it all, and its rope stretches by the same `m g L₀ / (E A)`. Read without the free motion's drift, as the general
/// solver's was not, the damper took `c g h / 2` of the weight and the rope stretched two thirds short of it. Tolerance
/// 0.5 %.
#[test]
fn a_damped_rope_straight_to_its_load_stretches_by_its_weight() {
    let mut w = World::default();
    let g = w.settings().g().value();
    let (kg, length) = (5000.0, 4.0);
    let anchor = fixed(&mut w, DVec3::new(0.0, 8.0, 0.0));
    let load = block(&mut w, DVec3::new(0.0, 8.0 - length, 0.0), kg);
    let rope = w.add_rope(&straight(anchor, load, kg * g)).unwrap();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    let free = w.rope_free_length(rope, 0).unwrap().value();
    let (stretch, expected) = (w.rope_span_length(rope, 0).unwrap().value() - free, kg * g * free / EA);
    assert!((stretch / expected - 1.0).abs() < 5e-3, "the rope stretched {stretch} m against {expected} m");
    assert_eq!(w.faults(), 0);
}

/// A heavily damped rope's block held against its head, saved and restored, goes on as the world it was saved from, to
/// the bit (decisions §124): the block's contacts solved in its rope's block and the damper's rate read from the
/// substep's start are rebuilt each substep from the saved state, with nothing of their own to save.
#[test]
fn a_damped_two_blocked_rope_restores_bit_for_bit() {
    let (mut w, hinge, block, rope, ..) = two_block_rig(1500.0, 0.05);
    // The block meets the head at about 2.3 s.
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    let mut back = World::restore(&w.save().unwrap()).unwrap();
    for n in 0..120 {
        sixtieth(&mut w);
        sixtieth(&mut back);
        let (a, b) = (w.pose(block).unwrap(), back.pose(block).unwrap());
        assert!(a.position.to_array() == b.position.to_array(), "sixtieth {n}: {a:?} and {b:?}");
        assert!(a.rotation.to_array() == b.rotation.to_array(), "sixtieth {n}: {a:?} and {b:?}");
        assert!(rate(&w, hinge).to_bits() == rate(&back, hinge).to_bits(), "sixtieth {n}");
        let (ta, tb) = (w.rope_tension(rope, 0).unwrap().value(), back.rope_tension(rope, 0).unwrap().value());
        assert!(ta.to_bits() == tb.to_bits(), "sixtieth {n}: {ta} N and {tb} N");
    }
    assert_eq!(w.faults(), 0);
}
