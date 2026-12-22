//! The capstan limit and the band's stretch by hand (`tracks.md` §6.2).

use core::f64::consts::PI;

use kn_units::{CubicMeters, Meters, Newtons, NewtonsPerMeter, Radians, SquareMeters};

use super::*;
use crate::running::{Recoil, Undercarriage};

fn close(a: f64, b: f64, rel: f64) -> bool {
    (a - b).abs() <= rel * b.abs().max(1e-12)
}

#[test]
fn a_friction_drum_passes_force_to_its_capstan_limit() {
    // Half a turn at μ 0.3: e^{0.3π} = 2.566 332; the drive is the 1.566 332 left over the slack side.
    let slack = Newtons::new(1000.0);
    let half = Radians::new(PI);
    assert!(close(capstan_limit(slack, half, 0.3).value(), 2566.332, 1e-6));
    assert!(close(friction_drive(slack, half, 0.3).value(), 1566.332, 1e-6));
    // Wet mud halves μ: e^{0.15π} − 1 = 0.601 978, so the same drum drives less than half as hard.
    assert!(close(friction_drive(slack, half, 0.15).value(), 601.978, 1e-6));
    // No wrap or no friction passes nothing.
    assert!(friction_drive(slack, Radians::new(0.0), 0.3).value().abs() < 1e-12);
    assert!(friction_drive(slack, half, 0.0).value().abs() < 1e-12);
}

#[test]
fn the_band_carries_its_cords_stretch() {
    // Two 0.3 m wheels 1.5 m apart: the path is 3 + 0.6π m. A band 10 mm shorter, EA 8 MN, carries 8 MN × 0.01 / L₀.
    let path = 3.0 + 0.6 * PI;
    let band = Band { rest: Meters::new(path - 0.01), stiffness: Newtons::new(8.0e6) };
    let t = band.tension_at(Meters::new(0.3), Meters::new(0.3), Meters::new(1.5));
    let Some(t) = t else { panic!("the belt closes") };
    assert!(close(t.value(), 8.0e6 * 0.01 / (path - 0.01), 1e-9), "{}", t.value());
    // Slack carries nothing; wheels that overlap give no path.
    assert!(band.tension(Meters::new(path - 0.02)).value().abs() < 1e-12);
    assert!(band.tension_at(Meters::new(0.3), Meters::new(0.3), Meters::new(0.5)).is_none());
}

/// A band 40 mm shorter than its path with the adjuster shut, of 12 MN cords: `T = EA × 0.04 / L₀` and the little its own
/// weight hangs. With the wheels let 20 mm nearer it is half as tight, and where it is longer than its path it hangs as
/// a chain does.
#[test]
fn a_band_tightens_by_its_own_stretch() {
    let m = Meters::new;
    let path = |centres: f64| 2.0 * centres + 2.0 * PI * 0.6;
    let rest = path(2.5) - 0.04;
    let cords = Cords { stiffness: Newtons::new(12e6), strength: Newtons::new(240e3) };
    let gear = |centres: f64| Undercarriage {
        chain: m(rest),
        sprocket: m(0.6),
        idler: m(0.6),
        centres: m(centres),
        weight: NewtonsPerMeter::new(590.0),
        spans: vec![m(1.25); 2],
        cylinder: SquareMeters::new(0.005),
        recoil: Recoil { preload: Newtons::new(150e3), stiffness: NewtonsPerMeter::new(4e6), stroke: m(0.08) },
        cords: Some(cords),
    };
    let tight = |centres: f64| gear(centres).settle(CubicMeters::new(0.0)).map_or(f64::NAN, |s| s.tension.value());
    let hand = |short: f64| 12e6 * short / rest;
    assert!(close(tight(2.5), hand(0.04), 1e-3), "{} for {}", tight(2.5), hand(0.04));
    assert!(close(tight(2.49), hand(0.02), 5e-3), "{} for {}", tight(2.49), hand(0.02));
    // 40 mm to spare: `w √(Σ l³ / (24 s))`, with 0.8 mm more of it from its cords.
    let chain = Undercarriage { cords: None, ..gear(2.46) };
    let hangs = chain.settle(CubicMeters::new(0.0)).map_or(f64::NAN, |s| s.tension.value());
    assert!(
        close(tight(2.46), hangs / libm::sqrt(1.0 + rest * hangs / 12e6 / 0.04), 1e-3),
        "{} for {hangs}",
        tight(2.46)
    );
}
