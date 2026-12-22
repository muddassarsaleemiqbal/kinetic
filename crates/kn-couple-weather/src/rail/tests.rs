//! Rain and dew on a rail head set its adhesion, a train brakes for longer (issue #149), and leaves fall in autumn.

use kn_align::{Piece, Plan, Pose};
use kn_rail::creep::{Adhesion, Rolling, STEEL_SHEAR, peak};
use kn_rail::hertz::{contact_modulus, patch};
use kn_units::{KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, MetersPerSecond, Newtons, Pascals, Radians};
use kn_weather::Globe;
use kn_weather_synoptic::{Calendar, Ground, Settings};

use super::*;
use crate::testing::still;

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

/// The mean adhesion of a stop from 80 km/h, `V² / (2 g d)`, of a train braked at the adhesion peak of a head for a share
/// `wet` throughout (RL-05's ideal brake), stepped every 0.05 s.
fn mean(wet: f64) -> f64 {
    let adhesion = Adhesion::over(wet, 0.0, 0.0);
    let from = 80.0 / 3.6;
    let (mut v, mut d): (f64, f64) = (from, 0.0);
    while v > 0.0 {
        let (_, top) = peak(&contact(v.max(0.1) * 3.6), &adhesion).unwrap();
        let a = top * G;
        let step = (v / a).min(0.05);
        d += v * step - 0.5 * a * step * step;
        v -= a * step;
    }
    from * from / (2.0 * G * d)
}

/// A rail at the air's 12 °C.
fn rail() -> Rail {
    let surface = Surface::new(Column::rail(Kelvin::from_celsius(12.0).unwrap()), Film::default());
    Rail { surface, came: 0.0, wet: 0.0 }
}

/// A minute of rain at 2 mm/h brings 33 g/m², 33 times what covers a head, and leaves it wet; so do 20 g/m² of dew, and
/// snow. A train braked at the peak of adhesion then stops at RL-05's wet 0.18 to 0.24 (`rail.md` §3.1) against 0.35 to
/// 0.42 on a dry head. Dry air of 12 °C at 2 m/s has it dry again within the hour.
#[test]
fn rain_wets_the_rails_and_a_train_stops_later() {
    let dull = still(12.0, 0.0).around;
    let second = Seconds::new(1.0);
    let rain = Surroundings { rain: KilogramsPerSquareMeterSecond::new(2.0 / 3600.0), ..dull };
    let mut rail = rail();
    let mut over = 0.0;
    for _ in 0..60 {
        rail.step(second, &rain, &Cover::default());
        over += rail.came;
    }
    assert!((33.0..68.0).contains(&over) && rail.wet >= 1.0, "covered {over} times, {}", rail.wet);
    let (wet, dry) = (mean(rail.wet), mean(0.0));
    assert!((0.18..=0.24).contains(&wet) && (0.35..=0.42).contains(&dry), "wet {wet}, dry {dry}");
    (0..3_600).for_each(|_| rail.step(second, &dull, &Cover::default()));
    assert!(rail.wet < 0.01, "{}", rail.wet);
    let mut snowed = Cover::default();
    snowed.snow.water = KilogramsPerSquareMeter::new(2.0);
    rail.step(second, &dull, &snowed);
    assert!(rail.wet >= 1.0);
}

/// A clear, damp night: 6 °C air at 90 %, its dew point 4.5 °C, under a sky 75 W/m² short of the air's glow. The rail
/// sweats: at the dew point its two faces would still lose 0.8 · 75 − 1.5 · (2 · 5.8 + 2 · 0.8 · 4.9) = 31 W/m² that only dew
/// can bring, 31 / 2.49e6 = 12 mg a second to a square metre: its head is covered in a few minutes more than it cools in.
#[test]
fn a_rail_sweats_on_a_clear_night() {
    let calm = still(6.0, 0.0).around;
    let air = calm.air;
    let around = Surroundings {
        longwave: calm.longwave - kn_units::WattsPerSquareMeter::new(75.0),
        vapour: kn_weather_radiation::moist::vapour(air, 0.9),
        wind: MetersPerSecond::new(1.0),
        ..calm
    };
    let mut rail = rail();
    (0..6 * 3_600).for_each(|_| rail.step(Seconds::new(1.0), &around, &Cover::default()));
    assert!(rail.wet >= 1.0 && rail.surface.temperature() < air, "{rail:?}");
}

/// A 3 km line on a map of 2 km cells, from the middle of one, runs through two. A wood that a day at the height of the
/// fall would cover the heads from stands along its first kilometre. The year here is four days long, so its fall, 74 days
/// of a real one, lasts 0.81 days, on average at half its height: when it is over 1 − e^−0.405 = 0.333 of the heads
/// there are under leaves, none past the wood, and none anywhere before October.
#[test]
fn leaves_fall_on_the_line_in_autumn() {
    let ground = Ground { height: Meters::new(20.0), coast: Meters::new(30_000.0) };
    let settings = Settings { calendar: Calendar { season_days: 1.0 }, ..Settings::default() };
    let mut weather = WeatherWorld::new(settings, Globe::default(), 16, Meters::new(2_000.0), vec![ground; 256]);
    let mut network = Network::new();
    let start = Pose { x: Meters::new(0.0), z: Meters::new(0.0), heading: Radians::new(0.0) };
    let plan = Plan::new(start, &[Piece::Line { length: Meters::new(3_000.0) }]).unwrap();
    let edge = network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(1.435)).unwrap());
    let mut rails = Rails::new();
    let place = |[x, _, z]: [Meters; 3]| (x + Meters::new(9_000.0), Meters::new(9_000.0) - z);
    assert!(rails.keep((&mut network, edge), &weather, place));
    assert_eq!(rails.cells.len(), 2, "{:?}", rails.runs);
    rails.plant(Wood { edge, along: [0.0, 1_000.0].map(Meters::new), shed: 1.0 });
    rails.at = Seconds::new(2.0 * DAY);
    for step in 0..=288 {
        let now = Seconds::new(2.0 * DAY + 600.0 * f64::from(step));
        weather.skip(now, 1);
        rails.step(&mut network, &weather, now);
        let heads = network.heads(edge).unwrap();
        let [wood, open] = [500.0, 1_500.0].map(|station| heads.at(Meters::new(station)).leaves);
        assert!(open == 0.0 && (step > 142 || wood == 0.0), "step {step}: {wood}, {open}");
        assert!(step < 288 || (wood - 0.333).abs() < 0.005, "{wood}");
    }
}
