//! The blades' own pendulum rate, and ground resonance against Deutsch's rule and Coleman's rate of growth.

use kn_units::{KilogramMetersSquared, Meters};

use super::*;
use crate::{Blade, Hub, Twist};

const RATE: f64 = 50.0;

/// Three blades of 4 m on hinges 0.2 m out, each 80 kg·m² about its hinge.
fn rotor() -> Rotor {
    let section = kn_aero_surface::Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.01,
        drag_lift: 0.01,
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
        reynolds: 0.0,
    };
    let blade = Blade {
        radius: Meters::new(4.0),
        chord: Meters::new(0.17),
        count: 3,
        root: 0.15,
        twist: Twist::Linear(Radians::new(-0.14)),
        section,
        slope: 5.73,
        induced: 1.0,
    };
    Rotor {
        blade,
        hub: Hub::Articulated,
        inertia: KilogramMetersSquared::new(80.0),
        hinge: Meters::new(0.2),
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: 0.97,
    }
}

fn hinge(damper: f64) -> LagHinge {
    LagHinge {
        damper: NewtonMeterSecondsPerRadian::new(damper),
        spring: NewtonMetersPerRadian::new(0.0),
        stop: Radians::new(0.5),
    }
}

/// How the sway of a hub of 600 kg grows, /s, on a side spring that puts it at `share` of the rate the blades' middle goes round at, damped by
/// `held`, N·s/m, with lag dampers of `damper`: the hub's sway fitted over the second and third second of four.
fn grows(share: f64, held: f64, damper: f64) -> f64 {
    let rotor = rotor();
    let rod = Rod::of(&rotor);
    let slow = RATE * det::sqrt(rod.first * rod.hinge / rod.inertia);
    let mass = 600.0;
    let spring = mass * (share * (RATE - slow)) * (share * (RATE - slow));
    let state = State::new(&rotor);
    let mut lag = Lag::new(&rotor, hinge(damper));
    lag.push(0, Radians::new(1.0e-4));
    let dt = 1.0 / 2400.0;
    let (mut x, mut v, mut a, mut azimuth) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64);
    let mut most = [0.0_f64; 4];
    let mut t = 0.0;
    while t < 4.0 {
        let swayed = Swayed {
            azimuth: Radians::new(azimuth),
            spin: RadiansPerSecond::new(RATE),
            hub: DVec3::X * a,
            torque: NewtonMeters::new(0.0),
        };
        let given = lag.step(&rotor, &state, &swayed, Seconds::new(dt));
        a = (given.force.x - spring * x - held * v) / mass;
        v += a * dt;
        x += v * dt;
        azimuth += RATE * dt;
        for (i, m) in (0_u32..).zip(&mut most) {
            if (f64::from(i)..f64::from(i) + 1.0).contains(&t) {
                *m = m.max(x.abs());
            }
        }
        t += dt;
    }
    det::ln(most[2] / most[1])
}

/// One blade alone swings at `√(3e / 2(R − e))` of the rotor's rate, 0.281 of it here, by hand 14.05 rad/s.
#[test]
fn a_blade_lags_as_a_slow_pendulum() {
    let rotor = rotor();
    let state = State::new(&rotor);
    let mut lag = Lag::new(&rotor, hinge(0.0));
    lag.push(0, Radians::new(0.02));
    let swayed = Swayed {
        azimuth: Radians::new(0.0),
        spin: RadiansPerSecond::new(RATE),
        hub: DVec3::ZERO,
        torque: NewtonMeters::new(0.0),
    };
    let (mut before, mut turns, mut t) = (0.02, Vec::new(), 0.0);
    while t < 3.0 {
        let _ = lag.step(&rotor, &state, &swayed, Seconds::new(1.0 / 240.0));
        t += 1.0 / 240.0;
        let now = lag.angle(0).value();
        if now * before < 0.0 {
            turns.push(t);
        }
        before = now;
    }
    let half = (turns[turns.len() - 1] - turns[0]) / f64::from(u32::try_from(turns.len() - 1).unwrap());
    let rate = core::f64::consts::PI / half;
    let hand = RATE * det::sqrt(1.5 * 0.2 / 3.8);
    assert!((rate / hand - 1.0).abs() < 0.01, "{rate} rad/s against {hand}");
}

/// A hub that sways at the rate the blades' middle goes round it at grows by itself at Coleman's rate; at two thirds of that rate and at one
/// and a half times it does not. Damped both in its undercarriage and on the blades' hinges by a fifth more than Deutsch's rule asks it dies
/// away, by a fifth less it grows, and all the damping in the world on one of them alone does not stop it.
#[test]
fn a_hub_on_its_undercarriage_shakes_itself_apart_where_deutschs_rule_says() {
    let rotor = rotor();
    let rod = Rod::of(&rotor);
    let slow = RATE * det::sqrt(rod.first * rod.hinge / rod.inertia);
    let whirl = RATE - slow;
    let (mass, blades) = (600.0, 3.0);
    let product = blades * rod.first * rod.first * whirl * whirl * whirl / (4.0 * mass * rod.inertia * slow);
    let hand = 0.5 * det::sqrt(product);
    let free = grows(1.0, 0.0, 0.0);
    println!("grows at {free} /s against {hand}; {} and {}", grows(0.67, 0.0, 0.0), grows(1.5, 0.0, 0.0));
    assert!((free / hand - 1.0).abs() < 0.15, "{free} /s against {hand}");
    assert!(grows(0.67, 0.0, 0.0).abs() < 0.2 * hand && grows(1.5, 0.0, 0.0).abs() < 0.2 * hand);
    // Both damped alike: c/M = C/I = √product.
    let both = |share: f64| {
        let each = share * det::sqrt(product);
        grows(1.0, each * mass, each * rod.inertia)
    };
    println!("a fifth less {}, a fifth more {}", both(0.8), both(1.2));
    assert!(both(0.8) > 0.0 && both(1.2) < 0.0, "{} and {}", both(0.8), both(1.2));
    assert!(grows(1.0, 0.0, 3.0 * det::sqrt(product) * rod.inertia) > 0.0, "the blades' dampers alone stopped it");
}

/// A blade broken off at its hinge swings nothing and pulls nothing, and what is left of one broken half way out swings the faster, `√(3e / 2 a (R − e))` of the
/// rotor's rate for the share `a` of its length beyond the hinge that it keeps.
#[test]
fn a_broken_blade_swings_as_what_is_left_of_it() {
    let rotor = rotor();
    let swayed = Swayed {
        azimuth: Radians::new(0.0),
        spin: RadiansPerSecond::new(RATE),
        hub: DVec3::ZERO,
        torque: NewtonMeters::new(0.0),
    };
    let quarter = |at: f64| {
        let (mut state, mut lag) = (State::new(&rotor), Lag::new(&rotor, hinge(0.0)));
        let _ = state.cut(&rotor, 0, at);
        lag.push(0, Radians::new(0.02));
        let (dt, mut t, mut pull) = (1.0e-4, 0.0, 0.0_f64);
        while t < 0.2 && lag.angle(0).value() > 0.0 {
            pull = pull.max(lag.step(&rotor, &state, &swayed, Seconds::new(dt)).force.length());
            t += dt;
        }
        (t, pull)
    };
    let kept = (0.5 * 4.0 - 0.2) / 3.8;
    let hand = 0.5 * core::f64::consts::PI / (RATE * det::sqrt(1.5 * 0.2 / (3.8 * kept)));
    let (falls, pulls) = quarter(0.5);
    assert!((falls / hand - 1.0).abs() < 0.01 && pulls > 0.0, "{falls} s against {hand}");
    assert_eq!(quarter(0.05).1, 0.0);
}
