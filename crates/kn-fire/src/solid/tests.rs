//! Solids lighting and burning, by hand and against tests.

use super::*;

const DT: Seconds = Seconds::new(1.0 / 60.0);
const AIR: Kelvin = Kelvin::STANDARD_AMBIENT;

fn tyre() -> Solid {
    Solid::new(Stuff::RUBBER, Kilograms::new(40.0), SquareMeters::new(2.5), AIR)
}

/// Seconds until `flux` lights it, `None` within `most`.
fn lights(mut s: Solid, flux: f64, pilot: bool, most: u32) -> Option<f64> {
    for k in 0..most * 60 {
        s.step(flux, pilot, (AIR, 1.0), DT);
        if s.burns() {
            return Some(f64::from(k) / 60.0);
        }
    }
    None
}

/// Rubber's critical flux is 16 kW/m² by the losses at 664 K. At 50 kW/m² it lights with a flame near in the time the
/// thick solid's law gives, `π/4 k ρ c (ΔT/q″)²` = 34 s without losses, and later by them; at 15 never; with no flame at
/// 25 never, and at 60 only after several times as long.
#[test]
fn rubber_lights_as_a_thick_solid() {
    let critical = Stuff::RUBBER.critical(AIR);
    assert!((15e3..17e3).contains(&critical), "{critical}");
    let near = lights(tyre(), 50e3, true, 600).unwrap();
    assert!((34.0..60.0).contains(&near), "{near}");
    assert_eq!(lights(tyre(), 15e3, true, 3_600), None);
    assert_eq!(lights(tyre(), 25e3, false, 3_600), None);
    let alone = lights(tyre(), 60e3, false, 600).unwrap();
    assert!(alone > 2.5 * lights(tyre(), 60e3, true, 600).unwrap(), "{alone}");
}

/// A 40 kg lorry tyre lit at one place burns over its whole face in some minutes under its own flame, gives at most
/// `χ ṁ″ A ΔH` = 1.6 MW, and has given its 1.02 GJ when it is burnt out within the hour.
#[test]
fn a_tyre_burns_out() {
    let mut s = tyre();
    let (mut heat, mut peak, mut time, mut at_peak) = (0.0, 0.0_f64, 0.0, 0.0);
    s.surface = 665.0;
    s.step(20e3, true, (AIR, 1.0), DT);
    while s.mass.value() > 0.0 {
        let q = s.step(20e3, false, (AIR, 1.0), DT).value();
        if q > 1.001 * peak {
            (peak, at_peak) = (q, time);
        }
        heat += q * DT.value();
        time += DT.value();
        assert!(time < 3_600.0, "{s:?}");
    }
    assert!((peak / 1.6e6 - 1.0).abs() < 0.01 && (heat / 1.024e9 - 1.0).abs() < 0.01, "{peak} {heat}");
    assert!(at_peak < 900.0, "{at_peak}");
}

/// Taken out of the heat it cools, no colder than the air; quenched and still under fire it lights again.
#[test]
fn it_cools_and_lights_again() {
    let mut s = tyre();
    for _ in 0..60 * 20 {
        s.step(50e3, false, (AIR, 1.0), DT);
    }
    let hot = s.surface().value();
    for _ in 0..60 * 600 {
        s.step(0.0, false, (AIR, 1.0), DT);
    }
    let cooled = s.surface().value();
    assert!(hot > 500.0 && cooled < 0.85 * hot && cooled >= AIR.value(), "{hot} {cooled}");
    s.surface = 700.0;
    s.step(50e3, true, (AIR, 1.0), DT);
    assert!(s.burns());
    s.quench();
    assert!(!s.burns());
    s.step(50e3, true, (AIR, 1.0), DT);
    assert!(s.burns());
}
