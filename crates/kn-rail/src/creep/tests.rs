//! Creep against `rail.md` §8: RL-02, Polach's linear limit is Kalker's and the dry peak lies at 2–5 % creep; RL-05 in
//! its form without a body, the adhesion an ideally controlled brake finds over an 80–0 km/h stop.

use kn_units::{MetersPerSecond, Newtons, Pascals, RadiansPerMeter};
use libm::sqrt;

use super::adhesion::{LEAVES, SANDED};
use super::{Adhesion, Creepage, Railhead, Rolling, STEEL_SHEAR, force, kalker, peak};
use crate::hertz::{contact_modulus, patch};

const G: f64 = 9.81;

/// RL-01's contact: 100 kN of a 0.46 m wheel on a 300 mm crown, steel on steel.
fn contact(kmh: f64) -> Rolling {
    let steel = (Pascals::new(210e9), 0.28);
    let p = patch(Newtons::new(100e3), (1.0 / 0.46, 1.0 / 0.3), contact_modulus(steel, steel)).unwrap();
    Rolling {
        load: Newtons::new(100e3),
        along: p.along,
        across: p.across,
        speed: MetersPerSecond::new(kmh / 3.6),
        shear: STEEL_SHEAR,
    }
}

/// RL-02: with `k_A = k_S = 1` Polach's small-creep force is Kalker's linear theory, longitudinally and laterally with
/// spin, to 0.5 %.
#[test]
fn polach_is_kalker_at_small_creep() {
    let rolling = contact(80.0);
    let (a, b) = (rolling.along.value(), rolling.across.value());
    let c = kalker(rolling.along, rolling.across).unwrap();
    let unreduced = Adhesion { stick: 1.0, slip: 1.0, ..Railhead::Dry.adhesion() };
    let gab = STEEL_SHEAR.value() * a * b;

    let xi = 1e-7;
    let along = force(&rolling, Creepage { longitudinal: xi, ..Creepage::default() }, &unreduced);
    let kalker_x = -gab * c.c11 * xi;
    assert!((along.longitudinal.value() - kalker_x).abs() < 5e-3 * kalker_x.abs(), "{along:?} against {kalker_x}");

    let spin = 2e-5;
    let creep = Creepage { longitudinal: 0.0, lateral: xi, spin: RadiansPerMeter::new(spin) };
    let across = force(&rolling, creep, &unreduced);
    let kalker_y = -gab * (c.c22 * xi + sqrt(a * b) * c.c23 * spin);
    assert!((across.lateral.value() - kalker_y).abs() < 5e-3 * kalker_y.abs(), "{across:?} against {kalker_y}");
    assert!(across.longitudinal.value().abs() < 1e-12);
}

/// RL-02: on dry rail with Polach's typical set the adhesion peaks between 2 and 5 % creep, at the speeds of Polach's
/// locomotive measurements and above.
#[test]
fn dry_adhesion_peaks_at_two_to_five_percent() {
    for kmh in [30.0, 40.0, 80.0] {
        let (creep, top) = peak(&contact(kmh), &Railhead::Dry.adhesion()).unwrap();
        assert!((0.02..=0.05).contains(&creep), "{kmh} km/h: peak {top} at {creep}");
    }
}

/// The mean adhesion of an 80–0 km/h stop braked at the adhesion peak throughout: `V₀² / (2 g d)` over the stopping
/// distance `d`, stepped every 0.05 s.
fn stop(state: Railhead) -> f64 {
    let adhesion = state.adhesion();
    let (v0, dt): (f64, f64) = (80.0 / 3.6, 0.05);
    let (mut v, mut d) = (v0, 0.0);
    while v > 0.0 {
        let (_, top) = peak(&contact(v.max(0.1) * 3.6), &adhesion).unwrap();
        let a = top * G;
        let step = (v / a).min(dt);
        d += v * step - 0.5 * a * step * step;
        v -= a * step;
    }
    v0 * v0 / (2.0 * G * d)
}

/// RL-05 without a body: each state's stop lies in its published range (`rail.md` §3.1; Arias-Cuevas et al. 2010;
/// Lewis et al. 2011), and the identified leaves and sanded `μ₀` give the published 0.05 and 0.25 at 40 km/h.
#[test]
fn braking_adhesion_of_each_rail_head() {
    for (state, lo, hi) in [
        (Railhead::Dry, 0.35, 0.42),
        (Railhead::Wet, 0.18, 0.24),
        (Railhead::Leaves, 0.03, 0.07),
        (Railhead::Sanded, 0.22, 0.32),
    ] {
        let mean = stop(state);
        assert!((lo..=hi).contains(&mean), "{state:?}: {mean}");
    }
    for (state, mu0, published) in [(Railhead::Leaves, LEAVES, 0.05), (Railhead::Sanded, SANDED, 0.25)] {
        let (_, top) = peak(&contact(40.0), &state.adhesion()).unwrap();
        assert!((top - published).abs() < 5e-3 * published, "{state:?} μ₀ {mu0}: peak {top}");
    }
}
