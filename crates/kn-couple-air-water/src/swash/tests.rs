//! The control run by hand, and a boosted rotor that takes its collective back.

use kn_aero_rotor::{
    Blade, Controls, Hub, Links, MEASURED_INDUCED, Motion, Rotor, State, Twist, measured_slope, tip_factor,
};
use kn_aero_surface::Section;
use kn_math::DVec3;
use kn_units::{
    KilogramMetersSquared, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, NewtonMetersPerRadian,
    Radians, RadiansPerSecond, Seconds,
};

use super::ControlRun;

const SPIN: f64 = 42.0;
const STEP: Seconds = Seconds::new(1.0 / 240.0);

/// A 2 t helicopter's: three blades of 5 m by 0.3 m, each 100 kg·m² about its hinge.
fn three_blades() -> Rotor {
    let section = Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.01,
        drag_lift: 0.0,
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
        reynolds: 0.0,
    };
    Rotor {
        blade: Blade {
            radius: Meters::new(5.0),
            chord: Meters::new(0.3),
            count: 3,
            root: 0.15,
            twist: Twist::Linear(Radians::new(-8.0_f64.to_radians())),
            section,
            slope: measured_slope(Meters::new(5.0), Meters::new(0.3)),
            induced: MEASURED_INDUCED,
        },
        hub: Hub::Articulated,
        inertia: KilogramMetersSquared::new(100.0),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: tip_factor(3, 0.006),
    }
}

fn run(rotor: &Rotor, controls: &Controls) -> ControlRun {
    ControlRun::new(rotor, RadiansPerSecond::new(SPIN), (Meters::new(0.9), Meters::new(1.2)), controls)
}

/// A steady 90 N·m on a collective lever that moves 0.9 m a radian is 100 N in the hand, and the run gives by
/// `90 / (3 · 25 I_θ Ω²)`, with `I_θ = (3 · 100 / 25) · 0.3² / 12 = 0.09` kg·m²: 7.6 mrad. A boost of 150 N·m takes it
/// from the hand and leaves the give.
#[test]
fn the_hand_holds_what_the_boost_does_not() {
    let rotor = three_blades();
    let asked = Controls { collective: Radians::new(0.2), ..Controls::default() };
    let links = Links { collective: NewtonMeters::new(90.0), ..Links::default() };
    for (boost, held) in [(0.0, 100.0), (150.0, 0.0)] {
        let mut run = run(&rotor, &asked);
        run.boost = NewtonMeters::new(boost);
        for _ in 0..480 {
            let _ = run.step(&asked, &links, STEP);
        }
        let give = 0.2 - run.controls().collective.value();
        assert!((give - 90.0 / (75.0 * 0.09 * SPIN * SPIN)).abs() < 1e-9, "gives {give}");
        assert!((run.hands()[0].value() - held).abs() < 1e-6, "{:?}", run.hands());
    }
}

/// Servo transparency: the rotor flown at 60 m/s with 0.1 rad of collective is held by a boost of 400 N·m and by no
/// hand. Pulled to 0.35 rad its retreating blades stall, the links ask for more than the boost and the pilot hold
/// together, and the collective stands well short of what is asked.
#[test]
fn a_hard_pull_at_speed_takes_the_collective_back() {
    let rotor = three_blades();
    let motion = Motion {
        air: DVec3::new(60.0, 0.0, 0.0),
        rate: DVec3::ZERO,
        acceleration: DVec3::ZERO,
        spin: RadiansPerSecond::new(SPIN),
        density: KilogramsPerCubicMeter::new(1.225),
        sound: MetersPerSecond::new(340.3),
        height: None,
    };
    let at = |collective: f64| Controls {
        collective: Radians::new(collective),
        sine: Radians::new(-0.08),
        ..Controls::default()
    };
    let (mut state, mut run) = (State::new(&rotor), run(&rotor, &at(0.1)));
    run.boost = NewtonMeters::new(400.0);
    for (asked, short) in [(0.1, 0.0..0.03), (0.35, 0.05..0.3)] {
        let (mut stands, mut hand) = (0.0, 0.0);
        for step in 0..480 {
            let controls = run.step(&at(asked), &state.links(), STEP);
            let _ = state.step(&rotor, &motion, &controls, STEP);
            if step >= 240 {
                stands += controls.collective.value() / 240.0;
                hand += run.hands()[0].value() / 240.0;
            }
        }
        println!("asked {asked}: stands {stands:.3}, hand {hand:.0} N, links {:?}", state.links());
        assert!(short.contains(&(asked - stands)), "asked {asked}, stands {stands}");
        assert!((hand > 100.0) == (asked > 0.2), "hand {hand} N");
    }
}
