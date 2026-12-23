use super::*;

/// A 12 t single-drum roller's: 4.2 t shaking of the 7 t on it, 1.5 m by 2.13 m, 1.9 mm.
const DRUM: Drum =
    Drum { mass: Kilograms::new(4_200.0), radius: Meters::new(0.75), width: Meters::new(2.13), unbalance: 7.9 };
const LOAD: Newtons = Newtons::new(68.7e3);

fn bed(mega: f64) -> Bed {
    Bed { modulus: Pascals::new(mega * 1e6), density: KilogramsPerCubicMeter::new(1_900.0) }
}

fn run(drum: Drum, bed: &Bed, hertz: f64, load: Newtons) -> Shaking {
    let mut s = Shaking::new(drum);
    for _ in 0..960 {
        s.step(bed, load, RadiansPerSecond::new(hertz * core::f64::consts::TAU), Seconds::new(1.0 / 240.0));
    }
    s
}

/// Kröber's spring worked by hand at 60 MPa and 68.7 kN: `b` 43.2 mm, `z` 1.79 mm, 38.3 MN/m.
#[test]
fn a_drum_stands_on_soil_as_a_cylinder_on_a_half_space() {
    let (k, b) = DRUM.stands(&bed(60.0), LOAD);
    println!("{:.1} MN/m over {:.1} mm", k.value() / 1e6, b.value() * 1e3);
    assert!((k.value() / 38.3e6 - 1.0).abs() < 0.01 && (b.value() / 43.2e-3 - 1.0).abs() < 0.01);
}

/// Shaken gently, always on the soil, it swings as a mass on a spring and a damper does: `F / √((k − m ω²)² + (c ω)²)`, its blows
/// its load and what that swing makes of the spring and the damper, both within 2 %. Its load is held on the mean.
#[test]
fn a_gently_shaken_drum_swings_as_an_oscillator() {
    let gentle = Drum { unbalance: 0.4, ..DRUM };
    let (b, w) = (bed(30.0), 30.0 * core::f64::consts::TAU);
    let s = run(gentle, &b, 30.0, LOAD);
    let push = gentle.throws(RadiansPerSecond::new(w)).value();
    let (k, breadth) = gentle.stands(&b, Newtons::new(LOAD.value() + push));
    let c = 1_900.0 * libm::sqrt(30e6 * 0.7 / (1.3 * 0.4 * 1_900.0)) * breadth.value() * 2.13;
    let swing = push / libm::hypot(k.value() - 4_200.0 * w * w, c * w);
    let blow = LOAD.value() + swing * libm::hypot(k.value(), c * w);
    println!(
        "{:.3} mm for {:.3}, {:.1} kN for {:.1}",
        s.swings().value() * 1e3,
        swing * 1e3,
        s.blow().unwrap().value() / 1e3,
        blow / 1e3
    );
    println!("{:.1} W for {:.1}", s.power().value(), 0.5 * c * w * w * swing * swing);
    assert_eq!(s.goes(), Goes::Pressing);
    assert!((s.swings().value() / swing - 1.0).abs() < 0.02 && (s.blow().unwrap().value() / blow - 1.0).abs() < 0.02);
    assert!((s.power().value() / (0.5 * c * w * w * swing * swing) - 1.0).abs() < 0.03);
}

/// As the soil under it stiffens the drum stays on it, then lifts off it each turn, then lands every other one: at 18, 45 and 70 MPa. Its blows
/// grow from 1.4 to near 5 times its load, and its meter reads nothing till it lifts and then more. Stopped, it lies still.
#[test]
fn a_drum_lifts_and_then_jumps_as_the_soil_packs() {
    let seen = [4.0, 18.0, 45.0, 70.0, 140.0].map(|e| {
        let s = run(DRUM, &bed(e), 30.0, LOAD);
        let blow = s.blow().unwrap().value() / LOAD.value();
        let (swings, power) = (s.swings().value() * 1e3, s.power().value() / 1e3);
        println!("{e:>4} MPa: {:?} {blow:.2} loads, meter {:.0}, {swings:.2} mm, {power:.1} kW", s.goes(), s.meter());
        (s.goes(), blow, s.meter())
    });
    assert_eq!(seen.map(|s| s.0), [Goes::Pressing, Goes::Pressing, Goes::Lifting, Goes::Jumping, Goes::Jumping]);
    assert!((1.3..1.6).contains(&seen[0].1) && (4.0..7.0).contains(&seen[3].1));
    assert!(seen.windows(2).all(|p| p[1].1 > p[0].1));
    assert!(seen[1].2 < 1.0 && seen[2].2 > 3.0 && seen[4].2 > seen[2].2);
    let mut s = run(DRUM, &bed(45.0), 30.0, LOAD);
    s.step(&bed(45.0), LOAD, RadiansPerSecond::new(0.0), Seconds::new(1.0 / 240.0));
    assert!(s.goes() == Goes::Still && s.blow().is_none());
}
