//! The stops' blow and a broken blade's pull, by hand.

use kn_math::DVec3;
use kn_units::{KilogramsPerCubicMeter, Meters, Seconds};

use super::super::tests::{hover, light};
use super::super::{Controls, Hub, Motion, Rotor, State};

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

/// The same on hinges a twentieth of the radius out: a rod from 0.05 to 1 of the radius that has the inertia `I` about its inner end weighs
/// `3 I / 0.95²` over `R²`, its middle 0.525 out. Broken at half, 0.45 of it is left of 0.95, its middle at 0.275; at the hinge, nothing.
#[test]
fn a_hinge_out_from_the_shaft_moves_the_blades_weight_out() {
    let mut rotor = light(Hub::Articulated);
    let (radius, inertia, spin) = (rotor.blade.radius.value(), rotor.inertia.value(), 55.5);
    rotor.hinge = kn_units::Meters::new(0.05 * radius);
    let mass = 3.0 * inertia / (0.95 * 0.95 * radius * radius);
    for (left, by_hand) in [(1.0, mass * 0.525), (0.5, mass * (0.45 / 0.95) * 0.275), (0.05, 0.0), (0.02, 0.0)] {
        let by_hand = by_hand * radius * spin * spin;
        let pull = rotor.pull(left, spin);
        assert!((pull - by_hand).abs() <= 1e-9 * mass * radius * spin * spin, "{left}: {pull} N for {by_hand}");
    }
    let mut state = State::new(&rotor);
    state.cut(&rotor, 1, 0.5);
    let kept = 1.0 + (0.45_f64 / 0.95).powi(3);
    assert!((state.inertia(&rotor).value() / inertia - kept).abs() < 1e-9);
}

/// On hinges a twentieth of the radius out, broken at half the radius: `(0.5 − 0.05) / 0.95` of the rod is left with the cube of that of its inertia, and
/// what the hub is pulled by is the rod's that is gone, `½ μ (R² − (R/2)²) Ω²` with `μ = 3 I / (0.95 R)³`, a sixth more than of a rod from the shaft.
/// Its inertia about the shaft is `μ/3 (R³ − (R/2)³)`.
#[test]
fn a_blade_on_a_hinge_out_from_the_shaft_breaks_by_its_own_length() {
    let radius = 3.85;
    let rotor = Rotor { hinge: Meters::new(0.05 * radius), ..light(Hub::Articulated) };
    let mut state = State::new(&rotor);
    let _ = state.cut(&rotor, 1, 0.5);
    let (inertia, kept) = (rotor.inertia.value(), 0.45_f64 / 0.95);
    assert!((state.inertia(&rotor).value() / inertia - 1.0 - kept.powi(3)).abs() < 1e-12);
    let metre = 3.0 * inertia / (0.95 * radius).powi(3);
    let gone = rotor.about_shaft(0.5, 1.0).value();
    assert!((gone / (metre / 3.0 * radius.powi(3) * 0.875) - 1.0).abs() < 1e-12, "{gone}");
    let spin = 55.5;
    let force = state.step(&rotor, &vacuum(spin), &Controls::default(), Seconds::new(1.0e-6)).force;
    let by_hand = 0.5 * metre * radius * radius * 0.75 * spin * spin;
    assert!((force - DVec3::X * by_hand).length() < 1e-4 * by_hand, "{force} against {by_hand}");
    assert!((by_hand / (1.5 * inertia / radius * 0.75 * spin * spin) - 1.166).abs() < 1e-3);
}
