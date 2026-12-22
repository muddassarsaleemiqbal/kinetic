//! TY-03 (`tyres.md` §7): Rhyne's vertical stiffness, the gas law, and the ISO 6358-1 orifice; with permeation, rim
//! bottoming, the bead and liquid ballast.

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::{Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Newtons, Pascals, Seconds, SquareMeters};

use super::leak::bleed;
use super::{ATMOSPHERE, BEAD_GAP, Bead, CRITICAL_RATIO, Cavity, DISCHARGE, GAMMA, R_AIR, VerticalSpring, mass_flow};

const INCH: f64 = 0.0254;

/// A metric size's `(W, r₀, D_r)`.
fn size(width_mm: f64, aspect: f64, rim_in: f64) -> (Meters, Meters, Meters) {
    let w = width_mm * 1e-3;
    let rim = rim_in * INCH;
    (Meters::new(w), Meters::new(0.5 * rim + aspect * w), Meters::new(rim))
}

fn kelvin(celsius: f64) -> Kelvin {
    Kelvin::from_celsius(celsius).unwrap()
}

fn radial(width: Meters, free: Meters, sidewall: f64) -> VerticalSpring {
    VerticalSpring::rhyne((width, free), 2.346, (0.12, Pascals::from_bar(2.2)), (Meters::new(0.80 * sidewall), 2.5e6))
}

#[test]
fn rhyne_stiffness_of_a_205_60_r15_at_2_2_bar() {
    // TY-03: Rhyne (2005), 205/60R15 at 2.2 bar → 210 kN/m within 2 %; and the spike's 205/55R16, 211.1 kN/m.
    for (aspect, rim, want) in [(0.60, 15.0, 210e3), (0.55, 16.0, 211.1e3)] {
        let (w, r, _) = size(205.0, aspect, rim);
        let k = radial(w, r, aspect * 0.205).stiffness(Pascals::from_bar(2.2));
        let err = (k - want) / want;
        println!(
            "205/{}R{rim}: K_z {:.1} kN/m against {:.1} ({:+.2} %)",
            aspect * 100.0,
            k * 1e-3,
            want * 1e-3,
            err * 100.0
        );
        assert!(err.abs() <= 0.02);
    }
    // The carcass's share stays when the air is gone, and is f_c of the stiffness at the placard.
    let (w, r, _) = size(205.0, 0.60, 15.0);
    let s = radial(w, r, 0.123);
    let flat = s.stiffness(Pascals::new(0.0));
    assert!((flat / s.stiffness(Pascals::from_bar(2.2)) - 0.12).abs() < 1e-12);
}

#[test]
fn gas_law_from_20_to_50_celsius() {
    // TY-03: a closed cavity at a fixed volume, 2.20 bar gauge at 20 °C, warmed to 50 °C. The ideal gas law gives
    // p_abs ∝ T: (2.20 + 1.01325) · 323.15 / 293.15 − 1.01325 = 2.5288 bar, against the design's 2.53 within 2 %.
    let (w, r, rim) = size(205.0, 0.60, 15.0);
    let cavity = Cavity::of(r, rim, w, 0.0);
    let v = cavity.gas_volume(Meters::new(0.07), Meters::new(0.17), Meters::new(0.0));
    let air = Cavity::fill(Pascals::from_bar(2.20), kelvin(20.0), v);
    let warm = Cavity::gauge(Cavity::pressure(air, kelvin(50.0), v)).to_bar();
    let hand = (2.20 + 1.01325) * 323.15 / 293.15 - 1.01325;
    println!(
        "V_torus {:.2} L, air {:.2} g; 50 °C: {warm:.4} bar (hand {hand:.4}; design 2.53)",
        v.value() * 1e3,
        air.value() * 1e3
    );
    assert!((warm - hand).abs() < 1e-9);
    assert!((warm - 2.53).abs() / 2.53 <= 0.02);
    // Deflection shrinks the cavity and raises the pressure: the same air at 20 °C under a 20 mm deflection.
    let squeezed = cavity.gas_volume(Meters::new(0.07), Meters::new(0.17), Meters::new(0.02));
    let up = Cavity::gauge(Cavity::pressure(air, kelvin(20.0), squeezed)).to_bar();
    assert!(up > 2.20 && up < 2.25, "{up}");
}

/// The cavity of a 205/55R16 at 2.2 bar and 20 °C: its volume and air.
fn car() -> (kn_units::CubicMeters, Kilograms) {
    let (w, r, rim) = size(205.0, 0.55, 16.0);
    let v = Cavity::of(r, rim, w, 0.0).torus;
    (v, Cavity::fill(Pascals::from_bar(2.2), kelvin(20.0), v))
}

/// Seconds to blow down through `hole` to `floor` gauge, stepping at 60 Hz; and the worst relative error against the
/// analytic choked blowdown while choked.
fn blowdown(hole: SquareMeters, floor: Pascals) -> (f64, f64) {
    let (v, mut air) = car();
    let t = kelvin(20.0);
    let h = Seconds::new(1.0 / 60.0);
    let k = libm::sqrt(GAMMA) * libm::pow(2.0 / (GAMMA + 1.0), (GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)));
    let tau = v.value() / (DISCHARGE * hole.value() * k * libm::sqrt(R_AIR * t.value()));
    let p0 = Cavity::pressure(air, t, v).value();
    let mut worst: f64 = 0.0;
    for n in 1..=200_000 {
        air = bleed(air, hole, (v, t), h);
        let p = Cavity::pressure(air, t, v).value();
        let time = n as f64 * h.value();
        if ATMOSPHERE.value() / p <= CRITICAL_RATIO {
            // Choked: p = p₀ e^{−t/τ}, with permeation's 1e-8/s far below.
            let exact = p0 * libm::exp(-time / tau);
            worst = worst.max((p - exact).abs() / exact);
        }
        if Cavity::gauge(Pascals::new(p)).value() <= floor.value() {
            return (time, worst);
        }
    }
    (f64::INFINITY, worst)
}

#[test]
fn a_6_mm_puncture_blows_down_as_the_choked_orifice_law() {
    // TY-03: ISO 6358-1 choked orifice, C_d 0.60: the stepped blowdown against the analytic exponential within 1 %.
    let hole = SquareMeters::new(core::f64::consts::PI * 3e-3 * 3e-3);
    let (time, worst) = blowdown(hole, Pascals::from_kilopascals(5.0));
    println!("6 mm hole: choked-phase error {:.2e}; to 5 kPa gauge in {time:.1} s (design: ~10 s)", worst);
    assert!(worst <= 0.01);
    assert!(time > 5.0 && time < 20.0);
    let (nail, _) = blowdown(SquareMeters::new(0.2e-6), Pascals::from_kilopascals(5.0));
    let (gap, _) = blowdown(BEAD_GAP, Pascals::from_kilopascals(5.0));
    println!("0.2 mm² nail: {:.1} min (design: ~15 min); 400 mm² bead gap: {gap:.2} s (design: ~0.3 s)", nail / 60.0);
}

#[test]
fn orifice_flow_is_continuous_and_stops_at_the_atmosphere() {
    let (a, t) = (SquareMeters::new(1e-5), kelvin(20.0));
    let critical = Pascals::new(ATMOSPHERE.value() / CRITICAL_RATIO);
    let below = mass_flow(a, Pascals::new(critical.value() * (1.0 - 1e-9)), t).value();
    let above = mass_flow(a, Pascals::new(critical.value() * (1.0 + 1e-9)), t).value();
    assert!((below - above).abs() <= 1e-8 * above);
    assert!(mass_flow(a, ATMOSPHERE, t).value() == 0.0);
    // Falls monotonically to zero through the subsonic range.
    let mut last = f64::INFINITY;
    for i in 0..=20 {
        let p = critical.value() - (critical.value() - ATMOSPHERE.value()) * f64::from(i) / 20.0;
        let m = mass_flow(a, Pascals::new(p), t).value();
        assert!(m <= last);
        last = m;
    }
}

#[test]
fn permeation_loses_about_3_percent_a_month() {
    // FMVSS 138: τ = 8.755e7 s, so 30 days keep e^{−2,592,000 / τ} = 0.9708 of the gauge pressure.
    let (v, mut air) = car();
    let t = kelvin(20.0);
    for _ in 0..30 {
        air = bleed(air, SquareMeters::new(0.0), (v, t), Seconds::new(86_400.0));
    }
    let kept = Cavity::gauge(Cavity::pressure(air, t, v)).value() / Pascals::from_bar(2.2).value();
    println!("30 days: {:.3} % of the gauge pressure lost", (1.0 - kept) * 100.0);
    assert!((kept - libm::exp(-2_592_000.0 / 8.755e7)).abs() < 1e-9);
}

#[test]
fn the_rim_bottoms_on_folded_sidewalls() {
    let (w, r, _) = size(205.0, 0.55, 16.0);
    let s = radial(w, r, 0.55 * 0.205);
    let p = Pascals::from_bar(2.2);
    let travel = s.rim_travel.value();
    // Continuous at the travel, and the rim's stiffness past it.
    let at = s.force(Meters::new(travel), p).value();
    let past = s.force(Meters::new(travel + 1e-3), p).value();
    assert!((past - at - (s.stiffness(p) + 2.5e6) * 1e-3).abs() < 1e-6);
    assert!(!s.bottomed(Meters::new(travel)) && s.bottomed(Meters::new(travel + 1e-6)));
    // The deflection inverts the force on both sides, and a flat tyre bottoms under a car's corner.
    for d in [0.01, travel, travel + 0.01] {
        let f = s.force(Meters::new(d), p);
        assert!((s.deflection(f, p).value() - d).abs() < 1e-12);
    }
    assert!(s.bottomed(s.deflection(Newtons::new(4000.0), Pascals::new(0.0))));
    assert!(!s.bottomed(s.deflection(Newtons::new(4000.0), p)));
}

#[test]
fn the_bead_unseats_only_soft_and_pushed() {
    let a = Meters::new(0.07);
    let bead = Bead::CAR;
    // F_bead = 0.35 m · (p + 15 kPa) · 2a.
    assert!((bead.hold(Pascals::from_kilopascals(30.0), a).value() - 0.35 * 45e3 * 0.14).abs() < 1e-9);
    assert!(!bead.unseats(Pascals::from_bar(2.2), Newtons::new(1e5), a));
    assert!(!bead.unseats(Pascals::from_kilopascals(30.0), Newtons::new(2000.0), a));
    assert!(bead.unseats(Pascals::from_kilopascals(30.0), Newtons::new(-2300.0), a));
    assert!(!Bead::BEADLOCK.unseats(Pascals::from_kilopascals(30.0), Newtons::new(1e5), a));
}

/// Two beads of a 16 inch car tyre: 2 × 0.35 m × 235 kPa on 1.277 m of rim at 0.2032 m is 42.7 kN m; flat, 2.7; loose
/// under 4 kN, 0.35 × 4,000 × 0.2032 N m.
#[test]
fn the_bead_turns_its_tyre_by_its_friction() {
    let (rim, seated) = (Meters::new(0.2032), (false, Newtons::new(4e3)));
    let torque = |gauge, held| Bead::CAR.torque(Pascals::new(gauge), rim, held).value();
    assert!((torque(2.2e5, seated) - 42.68e3).abs() < 20.0, "{}", torque(2.2e5, seated));
    assert!((torque(0.0, seated) - 2_724.0).abs() < 2.0, "{}", torque(0.0, seated));
    assert!((torque(2.2e5, (true, Newtons::new(4e3))) - 284.48).abs() < 1e-9);
}

#[test]
fn liquid_ballast_weighs_the_wheel_and_stiffens_the_air() {
    // A 650/65R38 rear tractor tyre at 75 % fill, 1.1–1.28 t/m³ (the design's "~520 kg" is not what its formula
    // gives; §171). With a quarter of the room, the same deflection raises the pressure four times as much.
    let (w, r, rim) = size(650.0, 0.65, 38.0);
    let wet = Cavity::of(r, rim, w, 0.75);
    let dry = Cavity::of(r, rim, w, 0.0);
    let light = wet.ballast_mass(KilogramsPerCubicMeter::new(1100.0)).value();
    let heavy = wet.ballast_mass(KilogramsPerCubicMeter::new(1280.0)).value();
    println!("650/65R38: V_torus {:.0} L; ballast {light:.0}–{heavy:.0} kg", dry.torus.value() * 1e3);
    assert!((light - 0.75 * dry.torus.value() * 1100.0).abs() < 1e-9);
    let (a, b, d) = (Meters::new(0.25), Meters::new(0.55), Meters::new(0.06));
    let t = kelvin(20.0);
    let p0 = Pascals::from_kilopascals(120.0);
    let rise = |c: Cavity| {
        let air = Cavity::fill(p0, t, c.gas_volume(a, b, Meters::new(0.0)));
        Cavity::gauge(Cavity::pressure(air, t, c.gas_volume(a, b, d))).value() - p0.value()
    };
    let (rw, rd) = (rise(wet), rise(dry));
    println!("60 mm bump: pressure rise {:.1} kPa wet against {:.1} dry", rw * 1e-3, rd * 1e-3);
    assert!(rw > 3.5 * rd);
}
