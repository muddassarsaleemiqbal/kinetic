//! Dust, soot and hours on a running engine.

use core::f64::consts::PI;

use super::*;
use crate::intake::tests::petrol_four;

const DT: f64 = 1.0 / 240.0;

fn bench() -> (Engine, Service) {
    let e = Engine::new(petrol_four(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let oil = (SquareMetersPerSecond::new(68e-6), SquareMetersPerSecond::new(11.5e-6));
    (e, Service::new(0.055, Kilograms::new(4.0), oil))
}

/// Runs for `seconds` at 3,000 rpm in air of `dust`, each step standing for `faster` of them: the last step's inputs.
fn run(e: &mut Engine, s: &mut Service, dust: f64, (seconds, faster): (u32, f64)) -> Inputs {
    let mut i = Inputs::warm(0.0, 3_000.0 * PI / 30.0, DT, 1.0);
    let t_oil = Kelvin::from_celsius(105.0).unwrap();
    for _ in 0..seconds * 240 {
        s.feed(&mut i);
        let out = e.step(&i);
        i.theta += i.omega * DT;
        s.run(e, (&out, t_oil), KilogramsPerCubicMeter::new(dust), Seconds::new(DT * faster));
    }
    i
}

/// Two and a half hours in a gram of dust to the cubic metre, a dust storm's, fill the element and more than double its
/// drag; what it lets by opens the rings by a fortieth of a new set's gap. With the element torn the same dust wears the
/// engine out several times over.
#[test]
fn dust_fills_the_filter_or_wears_the_rings() {
    let (mut e, mut s) = bench();
    let i = run(&mut e, &mut s, 1e-3, (10, 900.0));
    let rings = e.condition(0).unwrap().rings;
    assert!(i.filter > 2.0 && (1.01..1.05).contains(&rings));
    let (mut e, mut s) = bench();
    s.sound = false;
    let i = run(&mut e, &mut s, 1e-3, (10, 900.0));
    assert!(i.filter <= 0.0 && e.condition(0).unwrap().rings > 10.0);
    s.change_element();
    assert!((s.drag() - 1.0).abs() < 1e-12);
    s.wet = 1.0;
    assert!((s.drag() - 12.0).abs() < 1e-12);
}

/// Oil at 105 °C is spent in three hundred hours. Its soot and its oxidation thicken it by
/// half, more than its shearing thins it; new oil puts it back.
#[test]
fn oil_ages_with_its_hours() {
    let (mut e, mut s) = bench();
    let hundred = run(&mut e, &mut s, 0.0, (10, 36_000.0)).oil_age;
    let old = run(&mut e, &mut s, 0.0, (20, 36_000.0)).oil_age;
    assert!((1.2..1.5).contains(&hundred) && old > hundred && (s.oil.oxidation() - 1.0).abs() < 1e-3);
    s.change_oil();
    let mut i = Inputs::warm(0.0, 100.0, DT, 0.0);
    s.feed(&mut i);
    assert!((i.oil_age - 1.0).abs() < 1e-12);
}
