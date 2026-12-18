//! Effective gravity, the gate, and PER-03 on the reduced model.

use kn_math::DVec3;
use kn_person_body::{Build, Layout};
use kn_units::{Meters, Seconds};

use super::*;
use crate::lipm::{G, Stance};

fn stance() -> Stance {
    Stance::of(&Layout::standing(Build::REFERENCE))
}

const DT: f64 = 1.0 / 240.0;

/// §2.2's truck bed: 2.0 m/s² forward tilts the up axis 11.53° forward; a roll's centripetal and Coriolis terms
/// enter; a lurch past 30° is clamped.
#[test]
fn effective_gravity_and_up() {
    let bed = Support { acceleration: DVec3::new(2.0, 0.0, 0.0), ..Support::default() };
    let up = up_axis(effective_gravity(&bed, DVec3::new(0.0, 1.0, 0.0), DVec3::ZERO));
    let lean = up.x.atan2(up.y).to_degrees();
    assert!((lean - (2.0 / G).atan().to_degrees()).abs() < 1e-12 && (lean - 11.53).abs() < 0.01, "{lean}");
    let spin = Support { spin: DVec3::new(0.0, 1.0, 0.0), ..Support::default() };
    let g = effective_gravity(&spin, DVec3::new(2.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 1.0));
    // −ω×(ω×r) = +2 x̂ (outwards); −2ω×v = −2 x̂.
    assert!((g - DVec3::new(0.0, -G, 0.0)).length() < 1e-12, "{g}");
    let wild = up_axis(DVec3::new(-20.0, -G, 0.0));
    assert!((wild.x.atan2(wild.y).to_degrees() - 30.0).abs() < 1e-9);
    assert_eq!(up_axis(DVec3::new(0.0, 3.0, 0.0)), DVec3::Y);
}

/// The gate passes a held acceleration after 40 ms, low-passed at 4 Hz, and nothing of a one-step spike.
#[test]
fn gate_persistence() {
    let mut gate = Gate::default();
    let mut out = DVec3::ZERO;
    for n in 0..240 {
        out = gate.push(n, DVec3::new(2.0, 0.0, 0.0), Seconds::new(DT));
    }
    assert!((out.x - 2.0).abs() < 0.01, "{out}");
    let mut gate = Gate::default();
    for n in 0..240 {
        let a = if n == 100 { 30.0 } else { 0.0 };
        assert_eq!(gate.push(n, DVec3::new(a, 0.0, 0.0), Seconds::new(DT)), DVec3::ZERO);
    }
}

/// The truck bed's onset: 0 → 2 m/s² at 5 m/s³, from 0.5 s.
fn onset(t: f64) -> f64 {
    (5.0 * (t - 0.5)).clamp(0.0, 2.0)
}

/// PER-03 (a), dry deck (μ 0.75): the lean settles at 11.5° ± 1.5°; side-on with a 0.30 m stance, no step; facing
/// forward with the feet together, at most one capture step and no fall; no slip.
#[test]
fn per03a_truck_bed_dry() {
    let s = stance();
    let side = ride(&s, Facing::SideOn { stance: Meters::new(0.30) }, 0.75, onset, Seconds::new(6.0));
    assert_eq!((side.steps, side.fell, side.slipped), (0, false, false), "{side:?}");
    assert!((side.lean.value().to_degrees() - 11.53).abs() <= 1.5, "{side:?}");
    let ahead = ride(&s, Facing::Forward, 0.75, onset, Seconds::new(6.0));
    assert!(ahead.steps <= 1 && !ahead.fell && !ahead.slipped, "{ahead:?}");
    assert!((ahead.lean.value().to_degrees() - 11.53).abs() <= 1.5, "{ahead:?}");
}

/// PER-03 (a), ice (μ 0.10 < 0.204): the boots slip.
#[test]
fn per03a_truck_bed_ice() {
    let s = stance();
    for facing in [Facing::Forward, Facing::SideOn { stance: Meters::new(0.30) }] {
        assert!(ride(&s, facing, 0.10, onset, Seconds::new(6.0)).slipped);
    }
}

/// PER-03 (b): a crane walkway swaying ±0.1 m at 0.4 Hz needs no step either way; ±0.2 m none side-on.
#[test]
fn per03b_sway() {
    let s = stance();
    let sway =
        |amp: f64| move |t: f64| -amp * (std::f64::consts::TAU * 0.4).powi(2) * (std::f64::consts::TAU * 0.4 * t).sin();
    for facing in [Facing::Forward, Facing::SideOn { stance: Meters::new(0.30) }] {
        let out = ride(&s, facing, 0.75, sway(0.1), Seconds::new(20.0));
        assert_eq!((out.steps, out.fell), (0, false), "{facing:?} {out:?}");
    }
    let out = ride(&s, Facing::SideOn { stance: Meters::new(0.30) }, 0.75, sway(0.2), Seconds::new(20.0));
    assert_eq!((out.steps, out.fell), (0, false), "{out:?}");
}

/// PER-03 (c): a one-step +30 m/s² spike: no step, and the centre of mass's velocity over the ground changes by
/// under 0.15 m/s.
#[test]
fn per03c_spike() {
    let s = stance();
    let spike = |t: f64| if (1.0..1.0 + DT).contains(&t) { 30.0 } else { 0.0 };
    let out = ride(&s, Facing::Forward, 0.75, spike, Seconds::new(3.0));
    assert_eq!((out.steps, out.fell), (0, false), "{out:?}");
    assert!(out.peak_ground_dv < 0.15, "{out:?}");
}
