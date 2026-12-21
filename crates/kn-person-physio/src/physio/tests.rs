//! The whole: a day's work through one person's physiology.

use kn_person_body::Build;
use kn_units::{Kelvin, Kilograms, MetersPerSecond, MetersPerSecondSquared, Seconds};

use super::{Activity, Physio};
use crate::metabolic::Surface;
use crate::thermal::{Medium, Surroundings};
use crate::vibration::SeatAcceleration;

fn k(celsius: f64) -> Kelvin {
    Kelvin::from_celsius(celsius).unwrap_or(Kelvin::ABSOLUTE_ZERO)
}

/// PER-15 and PER-16 through the whole: the jerrycan up the muddy slope in the cold drains the reserve and chills
/// the skin; seated in a warm cab the reserve refills; a time skip indoors dries the clothes and fills the reserve.
#[test]
fn a_cold_carry_then_the_cab() {
    let mut p = Physio::new(Build::REFERENCE);
    let gale = Surroundings {
        medium: Medium::Air,
        temperature: k(-10.0),
        radiant: k(-10.0),
        air_speed: MetersPerSecond::new(10.0),
        humidity: 0.8,
    };
    let carry = Activity {
        load: Kilograms::new(20.0),
        grade: 0.10,
        surface: Surface::Bog,
        speed: MetersPerSecond::new(1.2),
        ..Activity::moving(MetersPerSecond::new(1.2))
    };
    let mut r = p.readout();
    for _ in 0..60 {
        r = p.step(&carry, &gale, k(-10.0), Seconds::new(1.0));
    }
    eprintln!(
        "after a minute's carry: {:.1} W, W′ {:.0} J, exertion {:.2}",
        r.metabolic.value(),
        r.reserve.value(),
        r.exertion
    );
    assert!((r.metabolic.value() - 1_277.3).abs() < 1.0 && r.exertion > 0.4 && r.mist);
    for _ in 0..600 {
        r = p.step(&Activity::STANDING, &gale, k(-10.0), Seconds::new(1.0));
    }
    assert!(r.cold);
    let cab = Surroundings::still_air(k(20.0));
    for _ in 0..120 {
        r = p.step(&Activity::SEATED, &cab, k(15.0), Seconds::new(1.0));
    }
    assert!(r.exertion < 0.01 && !r.mist);
    let mut soaked = p.clothing();
    soaked.wetness = 1.0;
    p.wear(soaked);
    p.skip(Seconds::new(8.0 * 3_600.0), &cab, true);
    let r = p.readout();
    assert!(p.clothing().wetness == 0.0 && r.exertion == 0.0);
}

/// The seat's meter runs inside: a 6 Hz vertical sine on the seat reads about W_k's 1.06.
#[test]
fn the_seat_meter_inside() {
    let mut p = Physio::new(Build::REFERENCE);
    for i in 0..(60 * 240) {
        let a = core::f64::consts::SQRT_2 * kn_math::det::sin(2.0 * core::f64::consts::PI * 6.0 * f64::from(i) / 240.0);
        p.sample_seat(SeatAcceleration { vertical: MetersPerSecondSquared::new(a), ..SeatAcceleration::default() });
    }
    let ride = p.readout().ride.value();
    assert!((ride - 1.056).abs() < 0.01, "{ride}");
}
