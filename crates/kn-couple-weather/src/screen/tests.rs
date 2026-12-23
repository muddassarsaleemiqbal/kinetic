//! Glass in rain, on a frosty night and under a demister.

use super::*;
use kn_units::{KilogramsPerSquareMeterSecond, Pascals, WattsPerSquareMeter};
use kn_weather_radiation::moist::vapour;

fn celsius(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap()
}

/// Still, dull weather at `t` °C with `kind` falling at `mm` an hour on level ground, driven into at `speed`.
fn meets(t: f64, kind: PrecipKind, mm: f64, speed: f64) -> Meets {
    let air = celsius(t);
    let rate = KilogramsPerSquareMeterSecond::new(mm / 3600.0);
    let liquid = matches!(kind, PrecipKind::Rain);
    let around = Surroundings {
        sunlight: WattsPerSquareMeter::new(0.0),
        longwave: WattsPerSquareMeter::new(5.670_374_419e-8 * air.value().powi(4)),
        air,
        vapour: vapour(air, 0.9),
        pressure: Pascals::new(101_325.0),
        wind: MetersPerSecond::new(2.0),
        rain: if liquid { rate } else { KilogramsPerSquareMeterSecond::new(0.0) },
    };
    Meets { around, falls: (kind, rate), speed: MetersPerSecond::new(speed) }
}

fn pickup(t: f64) -> Screen {
    Screen::new(Radians::new(0.96), celsius(t))
}

/// Rain at 5 mm/h on glass 55° from level: standing, 5 cos 55° = 2.87 mm/h of it lands; at 25 m/s
/// `5 (cos 55° + 25 / 6.5 sin 55°)` = 18.6 mm/h, 0.0052 kg/m² a second (hand calculation), and the view is
/// `exp(−3 · 0.0052 / 1.5)` = 0.99 of itself after a second and all but gone in a minute with no wiper.
#[test]
fn a_fast_car_meets_more_rain() {
    let after = |speed: f64, seconds: u32| {
        let mut glass = pickup(10.0);
        (0..seconds * 10).for_each(|_| glass.step(&meets(10.0, PrecipKind::Rain, 5.0, speed), Seconds::new(0.1)));
        (glass.bears()[0].value(), glass.clear())
    };
    let ((still, _), (fast, clear)) = (after(0.0, 1), after(25.0, 1));
    assert!((still * 3600.0 - 2.87).abs() < 0.1, "{}", still * 3600.0);
    assert!((fast * 3600.0 - 18.6).abs() < 0.3 && (clear - 0.99).abs() < 0.002, "{} {clear}", fast * 3600.0);
    let (wet, blind) = after(25.0, 60);
    assert!((BEADS..1.2 * BEADS).contains(&wet) && blind < 0.85, "{wet} {blind}");
}

/// A clear night at −4 °C frosts it over white; a cab at 20 °C with its demister on clears it within twenty minutes, and
/// without one not in that time.
#[test]
fn a_demister_clears_the_nights_frost() {
    let night = meets(-4.0, PrecipKind::None, 0.0, 0.0);
    let open = Surroundings { longwave: WattsPerSquareMeter::new(200.0), ..night.around };
    let mut glass = pickup(-4.0);
    glass.set_cab(celsius(-4.0), false);
    for _ in 0..480 {
        glass.step(&Meets { around: open, ..night }, Seconds::new(60.0));
    }
    assert!(glass.bears()[2].value() > 0.02 && glass.clear() < 0.8, "{:?} {}", glass.bears(), glass.clear());
    let warmed = |demister: bool| {
        let mut glass = glass.clone();
        glass.set_cab(celsius(20.0), demister);
        (0..1200).for_each(|_| glass.step(&night, Seconds::new(1.0)));
        glass.clear()
    };
    let (with, without) = (warmed(true), warmed(false));
    assert!(with > without + 0.05 && with > 0.85, "{with} {without}");
}

/// Snow lies on cold glass and shuts the view out, a blade takes it off, and what falls on warm glass melts.
#[test]
fn snow_lies_until_it_is_wiped_or_melts() {
    let mut glass = pickup(-6.0);
    (0..600).for_each(|_| glass.step(&meets(-6.0, PrecipKind::DrySnow, 2.0, 10.0), Seconds::new(1.0)));
    assert!(glass.clear() < 0.02, "{}", glass.clear());
    glass.wipe(KilogramsPerSquareMeter::new(0.0));
    assert!(glass.clear() > 0.95, "{}", glass.clear());
    glass.set_cab(celsius(25.0), true);
    (0..900).for_each(|_| glass.step(&meets(-1.0, PrecipKind::WetSnow, 1.0, 0.0), Seconds::new(1.0)));
    let [water, ice, _, snow] = glass.bears().map(KilogramsPerSquareMeter::value);
    assert!(water > 0.01 && ice + snow < 0.01, "{water} {ice} {snow}");
}

/// Snow off a cab's roof lands on the glass and shuts the view out, and a blade cannot shift it: 20 kg/m² of it leaves nothing to see
/// through and stays through twenty passes, where a centimetre of fresh snow, 1 kg/m², goes with the first.
#[test]
fn snow_off_a_roof_covers_it_and_a_blade_cannot_shift_it() {
    let mut glass = pickup(-6.0);
    glass.covers(KilogramsPerSquareMeter::new(20.0));
    assert!(glass.clear() < 1e-6, "{}", glass.clear());
    for _ in 0..20 {
        glass.wipe(KilogramsPerSquareMeter::new(0.0));
    }
    let heaped = glass.bears()[3].value();
    println!("{heaped:.1} kg/m2 still on it, {:.4} of the view clear", glass.clear());
    assert!((heaped - 20.0).abs() < 1e-9 && glass.clear() < 1e-6);
    glass.scrape();
    assert!(glass.clear() > 0.95, "{}", glass.clear());
    glass.covers(SWEEPS);
    assert!(glass.clear() < 0.01);
    glass.wipe(KilogramsPerSquareMeter::new(0.0));
    assert!(glass.bears()[3].value().abs() < 1e-12 && glass.clear() > 0.95);
    glass.covers(KilogramsPerSquareMeter::new(-5.0));
    assert!(glass.bears()[3].value().abs() < 1e-12);
}
