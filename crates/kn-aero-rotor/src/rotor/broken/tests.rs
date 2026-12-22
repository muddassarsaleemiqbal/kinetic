//! The stops' blow and a broken blade's pull, by hand.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Seconds};

use super::super::tests::{hover, light};
use super::super::{Controls, Hub, Motion, State};

/// No air to speak of.
fn vacuum(spin: f64) -> Motion {
    Motion { density: KilogramsPerCubicMeter::new(1e-12), ..hover(spin) }
}

/// A teetering beam of two blades swinging up aft at 1 rad/s into its stop hands the hub all it had, `2 I · 1 rad/s`
/// about the teeter hinge, in one 0.1 ms step; clear of the stop it hands over nothing.
#[test]
fn a_stop_takes_the_beams_momentum_to_the_hub() {
    let rotor = light(Hub::Teetering);
    let dt = 1.0e-4;
    for (from, blow) in [(rotor.stop.value() - 0.5 * dt, 2.0 * rotor.inertia.value()), (0.0, 0.0)] {
        let mut state = State::new(&rotor);
        state.flaps[0].angle = from;
        state.flaps[0].rate = 1.0;
        let moment = state.step(&rotor, &vacuum(0.0), &Controls::default(), Seconds::new(dt)).moment;
        assert!((moment * dt - DVec3::NEG_Y * blow).length() < 1e-6, "{moment}");
        assert!((state.bump() * dt - blow).abs() < 1e-6 && state.flaps[0].angle <= rotor.stop.value());
    }
}

/// One of two blades broken at half its length: the whole one's `3 I / R²` at `R / 2` pulls the hub its way by
/// `1.5 I Ω² / R`, and the stub back by a quarter of it; the blades' inertia is `I (1 + 1/8)`. A cut beyond what is
/// left, or of a blade the rotor lacks, is refused.
#[test]
fn a_broken_blade_leaves_the_other_pulling() {
    let rotor = light(Hub::Rigid);
    let mut state = State::new(&rotor);
    assert_eq!(state.cut(&rotor, 1, 0.5), Some(1.0));
    assert_eq!((state.cut(&rotor, 1, 0.6), state.cut(&rotor, 2, 0.5)), (None, None));
    let inertia = rotor.inertia.value();
    assert!((state.inertia(&rotor).value() - 1.125 * inertia).abs() < 1e-9 * inertia);
    let spin = 55.5;
    let force = state.step(&rotor, &vacuum(spin), &Controls::default(), Seconds::new(1.0e-6)).force;
    let radius = rotor.blade.radius.value();
    let by_hand = (3.0 * inertia / (radius * radius)) * (0.5 * radius) * spin * spin * 0.75;
    assert!((force - DVec3::X * by_hand).length() < 1e-4 * by_hand, "{force} against {by_hand}");
}
