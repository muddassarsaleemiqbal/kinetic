//! The pitch links' loads by hand: the blades' flattening, the cyclic that costs nothing, and the section's own moment.

use kn_units::{KilogramsPerCubicMeter, Radians, Seconds};

use super::super::tests::{hover, light};
use super::super::{Controls, Hub, Motion, Rotor, State};
use crate::Twist;

const SPIN: f64 = 55.5;

/// AERO-04's rotor held rigid and untwisted.
fn plain() -> Rotor {
    let mut rotor = light(Hub::Rigid);
    rotor.blade.twist = Twist::Linear(Radians::new(0.0));
    rotor
}

/// The loads over a whole turn at `controls`, in air of `density`.
fn turn(rotor: &Rotor, density: f64, controls: Controls) -> [f64; 3] {
    let motion = Motion { density: KilogramsPerCubicMeter::new(density), ..hover(SPIN) };
    let mut state = State::new(rotor);
    let _ = state.step(rotor, &motion, &controls, Seconds::new(core::f64::consts::TAU / SPIN));
    let links = state.links();
    [links.collective, links.cosine, links.sine].map(kn_units::NewtonMeters::value)
}

/// With no air, two blades at a collective of 0.2 rad ask for `2 I_θ Ω² sin 0.2 cos 0.2`; at a cyclic of 0.1 rad they
/// swing by themselves, and the links hold only what `sin θ cos θ` falls short of `θ`, `⅔ θ³`: over a turn
/// `2 I_θ Ω² · ½ · ⅔ · ¾ · 0.1³` against the swing.
#[test]
fn blades_flatten_into_the_disc_and_swing_free_under_cyclic() {
    let rotor = plain();
    let whole = 2.0 * rotor.feathering().value() * SPIN * SPIN;
    let raised = turn(&rotor, 1e-12, Controls { collective: Radians::new(0.2), ..Controls::default() });
    assert!((raised[0] / (whole * 0.2_f64.sin() * 0.2_f64.cos()) - 1.0).abs() < 1e-6, "{raised:?}");
    let tilted = turn(&rotor, 1e-12, Controls { sine: Radians::new(0.1), ..Controls::default() });
    assert!(tilted[0].abs() + tilted[1].abs() < 1e-9 * whole, "{tilted:?}");
    assert!((tilted[2] / (-whole * 0.25 * 1e-3) - 1.0).abs() < 0.01, "{tilted:?}");
}

/// A section that pitches nose down by `c_m = −0.02` along its whole span asks for `N_b · 0.02 · ½ ρ c² Ω² R³ (B³ − r₀³) / 3`
/// more than one that does not, the drag-only tip `1 − B³` with it. Past its stall the same blade's pressure runs
/// back and the links' load climbs many times over.
#[test]
fn a_cambered_section_and_a_stalled_one_load_the_links() {
    let (mut rotor, density) = (plain(), 1.225);
    let at = |rotor: &Rotor, collective: f64| {
        turn(rotor, density, Controls { collective: Radians::new(collective), ..Controls::default() })[0]
    };
    let (clean, deep) = (at(&rotor, 0.07), at(&rotor, 0.45));
    rotor.blade.section.moment = -0.02;
    let (radius, chord) = (rotor.blade.radius.value(), rotor.blade.chord.value());
    let by_hand = 2.0 * 0.02 * 0.5 * density * (chord * SPIN).powi(2) * radius.powi(3) * (1.0 - 0.1_f64.powi(3)) / 3.0;
    let more = at(&rotor, 0.07) - clean;
    assert!((more / by_hand - 1.0).abs() < 0.02, "{more} against {by_hand}");
    let flattening = 2.0 * rotor.feathering().value() * SPIN * SPIN;
    let air =
        [clean - flattening * 0.07_f64.sin() * 0.07_f64.cos(), deep - flattening * 0.45_f64.sin() * 0.45_f64.cos()];
    println!("{air:?}");
    assert!(air[1] > 20.0 * air[0].abs(), "{air:?}");
}
