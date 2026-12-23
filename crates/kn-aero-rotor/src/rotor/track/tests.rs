//! A heavy blade's pull and a high one's path, by hand.

use kn_math::DVec3;
use kn_units::{Kilograms, KilogramsPerCubicMeter, Radians, Seconds};

use super::super::tests::{hover, light};
use super::super::{BladeSet, Controls, Hub, Motion, State};

/// 100 g more in one tip pulls the hub out along that blade by `w R Ω²`, by hand 1.2 kN at 55.5 rad/s on 3.85 m; set right, by nothing.
#[test]
fn a_heavy_tip_pulls_the_hub_round() {
    let rotor = light(Hub::Rigid);
    let mut state = State::new(&rotor);
    state.set_blade(&rotor, 0, BladeSet { weight: Kilograms::new(0.1), ..BladeSet::default() });
    let spin = 55.5;
    let still = Motion { density: KilogramsPerCubicMeter::new(1e-12), ..hover(spin) };
    let force = state.step(&rotor, &still, &Controls::default(), Seconds::new(1.0e-6)).force;
    let by_hand = 0.1 * rotor.blade.radius.value() * spin * spin;
    assert!((force - DVec3::X * by_hand).length() < 1e-3 * by_hand, "{force} against {by_hand}");
    state.set_blade(&rotor, 0, BladeSet::default());
    let force = state.step(&rotor, &still, &Controls::default(), Seconds::new(1.0e-6)).force;
    assert!(force.length() < 1e-3, "{force}");
}

/// Half a degree more pitch on one blade flies it higher than the next by `γ δ B⁴ / 8`, `γ` the rotor's Lock number at the blade's own lift
/// slope: the moment of its lift about its hinge over what flings it flat. The mean inflow is the same for both.
#[test]
fn a_blade_with_more_pitch_flies_above_the_others() {
    let rotor = light(Hub::Articulated);
    let mut state = State::new(&rotor);
    let more = 0.5_f64.to_radians();
    state.set_blade(&rotor, 0, BladeSet { pitch: Radians::new(more), ..BladeSet::default() });
    let motion = hover(55.5);
    let controls = Controls { collective: Radians::new(0.14), ..Controls::default() };
    let mut higher = 0.0;
    for step in 0..2400 {
        let _ = state.step(&rotor, &motion, &controls, Seconds::new(1.0 / 240.0));
        if step >= 1200 {
            higher += (state.flap(&rotor, 0) - state.flap(&rotor, 1)) / 1200.0;
        }
    }
    let by_hand = rotor.lock(motion.density) * more * rotor.tip.powi(4) / 8.0;
    println!("{higher} rad higher against {by_hand}");
    assert!((higher / by_hand - 1.0).abs() < 0.1, "{higher} rad higher against {by_hand}");
}
