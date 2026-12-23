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
/// a third, more than its shearing thins it; new oil puts it back.
#[test]
fn oil_ages_with_its_hours() {
    let (mut e, mut s) = bench();
    let hundred = run(&mut e, &mut s, 0.0, (10, 36_000.0)).oil_age;
    let old = run(&mut e, &mut s, 0.0, (20, 36_000.0)).oil_age;
    println!("{hundred:.3} of new after a hundred hours, {old:.3} after three");
    assert!((1.05..1.25).contains(&hundred) && old > hundred + 0.1 && (s.oil.oxidation() - 1.0).abs() < 1e-3);
    s.change_oil();
    let mut i = Inputs::warm(0.0, 100.0, DT, 0.0);
    s.feed(&mut i);
    assert!((i.oil_age - 1.0).abs() < 1e-12);
}

/// A cylinder that never lights washes a tenth of its petrol into the sump: at 3,000 rpm flat out a quarter of an hour of it makes the oil a tenth
/// thinner, and once it is lit again the petrol boils off. Milky with coolant, or hot and thinned past what a film needs, the same bearings
/// run bare on a gallery at its pressure.
#[test]
fn fuel_and_water_in_the_oil_take_the_bearings_film() {
    let (mut e, mut s) = bench();
    e.condition_mut(0).unwrap().spark = false;
    let i = run(&mut e, &mut s, 0.0, (3, 300.0));
    let wet = s.oil.fuel();
    println!("{:.1} % petrol, viscosity {:.2} of new", 100.0 * wet, i.oil_age);
    assert!(wet > 0.01 && i.oil_age < 0.92);
    e.condition_mut(0).unwrap().spark = true;
    run(&mut e, &mut s, 0.0, (10, 720.0));
    assert!(s.oil.fuel() < 0.1 * wet, "{}", s.oil.fuel());
    let bare = |water: f64, celsius: f64, age: f64| {
        let (mut e, _) = bench();
        let mut i = Inputs::warm(0.0, 3_000.0 * PI / 30.0, DT, 1.0);
        (i.oil_water, i.t_oil, i.oil_age, i.oil_pressure) = (water, 273.15 + celsius, age, Some(4e5));
        let from = e.bearings.temperature;
        for _ in 0..240 * 15 {
            e.step(&i);
            i.theta += i.omega * DT;
        }
        e.bearings.temperature - from
    };
    let (good, milky) = (bare(0.0, 105.0, 1.0), bare(0.14, 105.0, 1.0));
    let (hot, thin) = (bare(0.0, 150.0, 1.0), bare(0.0, 150.0, 0.3));
    println!("bearings {good:+.0} K, milky {milky:+.0} K; hot {hot:+.0} K, and thin {thin:+.0} K");
    assert!(milky > good + 60.0 && thin > hot + 30.0);
}
