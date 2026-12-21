//! Rain and dew on a rail head set its adhesion, and a train brakes for longer (issue #149).

use kn_rail::creep::{Railhead, Rolling, STEEL_SHEAR, peak};
use kn_rail::hertz::{contact_modulus, patch};
use kn_units::{KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, MetersPerSecond, Newtons, Pascals, Seconds};
use kn_weather::ground::Cover;
use kn_weather_surface::Road;

use super::{Line, rail_head};

const G: f64 = 9.81;

/// RL-01's contact: 100 kN of a 0.46 m wheel on a 300 mm crown, steel on steel, at `kmh`.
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

/// The stopping distance from 80 km/h of a train braked at its rail head's adhesion peak throughout (RL-05's ideal
/// brake), stepped every 0.05 s.
fn stop(state: Railhead) -> f64 {
    let adhesion = state.adhesion();
    let (mut v, mut d): (f64, f64) = (80.0 / 3.6, 0.0);
    while v > 0.0 {
        let (_, top) = peak(&contact(v.max(0.1) * 3.6), &adhesion).unwrap();
        let a = top * G;
        let step = (v / a).min(0.05);
        d += v * step - 0.5 * a * step * step;
        v -= a * step;
    }
    d
}

/// A rail head (no texture, draining off its 70 mm crown) rained on at 2 mm/h for a minute is wet, as is one with
/// 5 µm of dew, iced or under snow; a dry head is dry, a leafy one leafy and a sanded wet one sanded. A train braked at
/// the adhesion peak from 80 km/h then stops in a distance whose mean adhesion `V² / (2 g d)` is RL-05's wet 0.18 to
/// 0.24 (`rail.md` §3.1), against 0.35 to 0.42 on the dry head: 108 m against 61 m.
#[test]
fn rain_on_the_rails_lengthens_a_trains_stop() {
    let head = Road { texture: kn_units::Meters::new(0.0), drain_length: kn_units::Meters::new(0.035), slope: 0.05 };
    let mut rained = Cover::default();
    let rain = KilogramsPerSquareMeterSecond::new(2.0 / 3600.0);
    rained.film.step(&head, Seconds::new(60.0), rain, KilogramsPerSquareMeterSecond::new(0.0));
    let none = Line::default();
    assert_eq!(rail_head(&rained, none), Railhead::Wet, "film {:?}", rained.film);
    let mut dew = Cover::default();
    dew.film.water = KilogramsPerSquareMeter::new(5e-3);
    let mut iced = Cover::default();
    iced.film.ice = KilogramsPerSquareMeter::new(0.1);
    let mut snowed = Cover::default();
    snowed.snow.water = KilogramsPerSquareMeter::new(2.0);
    for cover in [dew, iced, snowed] {
        assert_eq!(rail_head(&cover, none), Railhead::Wet, "{cover:?}");
    }
    assert_eq!(rail_head(&Cover::default(), none), Railhead::Dry);
    assert_eq!(rail_head(&Cover::default(), Line { leaves: true, sanded: false }), Railhead::Leaves);
    assert_eq!(rail_head(&rained, Line { leaves: false, sanded: true }), Railhead::Sanded);
    let v0 = 80.0_f64 / 3.6;
    let mean = |d: f64| v0 * v0 / (2.0 * G * d);
    let (wet, dry) = (stop(rail_head(&rained, none)), stop(rail_head(&Cover::default(), none)));
    assert!((0.18..=0.24).contains(&mean(wet)) && (0.35..=0.42).contains(&mean(dry)), "wet {wet} m, dry {dry} m");
}
