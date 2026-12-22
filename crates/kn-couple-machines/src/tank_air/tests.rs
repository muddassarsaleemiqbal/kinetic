//! A tank's breath and the water it leaves, by hand.

use super::*;
use kn_math::DVec3;
use kn_storage::tank::{Shape, TankSpec};

const DAY: u32 = 24;

fn tank(litres: f64) -> Tank {
    let pickup = DVec3::new(0.0, -0.24, 0.0);
    let spec =
        TankSpec { shape: Shape::Box, walls: 0, size: DVec3::new(0.8, 0.5, 0.5), density: 835.0, baffles: 1, pickup };
    Tank::new(spec, CubicMeters::new(1e-3 * litres))
}

fn outside(celsius: f64, humidity: f64) -> Outside {
    let temperature = Kelvin::from_celsius(celsius).unwrap();
    Outside { pressure: Pascals::new(101_325.0), temperature, humidity }
}

/// A hundred days from 8 °C at night to 30 °C by day in air with its dew point at 12 °C. Shut in, the air of a tank all but empty
/// swings by `22 / 303` of an atmosphere, 0.07 bar, and its valves hold 0.13 between them: it holds its breath and stays dry.
/// Open to the air it takes in 14 L each night and drops the 10.7 less 8.3 g/m³ they cannot keep.
#[test]
fn a_season_of_nights_leaves_a_little_water() {
    let dew = saturation(Kelvin::from_celsius(12.0).unwrap()).value();
    let grams = |litres: f64, open: bool| {
        let tank = tank(litres);
        let mut air = TankAir::new(&tank, &outside(8.0, 1.0));
        for hour in 0..100 * DAY {
            let phase = f64::from(hour % DAY) / f64::from(DAY) * core::f64::consts::TAU;
            let celsius = 19.0 - 11.0 * libm::cos(phase);
            let now = outside(celsius, 1.0);
            let now = Outside { humidity: dew / saturation(now.temperature).value(), ..now };
            air.step(&tank, &now, now.temperature, Seconds::new(3_600.0));
            if open {
                air.open(&tank, &now);
            }
        }
        1e6 * air.water().value()
    };
    let (holds, open, full) = (grams(5.0, false), grams(5.0, true), grams(180.0, true));
    println!("100 days: {holds:.2} g behind its cap, {open:.2} g open, {full:.2} g open and full");
    let hand = 100.0 * 195.0e-3 * (22.0 / 303.15) * (10.7 - 8.3);
    assert!((open / hand - 1.0).abs() < 0.4, "{open} against {hand}");
    assert!(holds < 0.5 * open && (full / open - 20.0 / 195.0).abs() < 0.03);
}

/// Warmed 40 K shut in, its air goes up by `40 / 293` of an atmosphere; behind sound valves it stops at 0.1 bar. Rolled over, the
/// ball shuts it, and it is as if blocked.
#[test]
fn it_vents_upright_and_shuts_rolled_over() {
    let warmed = |blocked: bool, over: bool| {
        let mut tank = tank(50.0);
        let mild = outside(20.0, 0.5);
        let mut air = TankAir::new(&tank, &mild);
        air.blocked = blocked;
        if over {
            tank.settle(DVec3::new(0.0, -9.81, 0.0));
        }
        for _ in 0..600 {
            air.step(&tank, &mild, Kelvin::from_celsius(60.0).unwrap(), Seconds::new(1.0));
        }
        air.gauge().value()
    };
    let shut = 101_325.0 * 40.0 / 293.15;
    assert!((warmed(false, false) - 10e3).abs() < 1.0, "{}", warmed(false, false));
    assert!((warmed(true, false) / shut - 1.0).abs() < 1e-9 && (warmed(false, true) / shut - 1.0).abs() < 1e-9);
}

/// 3 L of water stand 7.5 mm deep and the pick-up's mouth is 10 mm up: on the level it draws fuel. With 5 L it draws water,
/// and so it does with 3 L nose down, where the water runs together.
#[test]
fn the_pick_up_finds_the_water() {
    let mut t = tank(60.0);
    let mut air = TankAir::new(&t, &outside(20.0, 0.5));
    air.wet(CubicMeters::new(3e-3));
    assert!(!air.drawn(&t));
    air.wet(CubicMeters::new(2e-3));
    assert!(air.drawn(&t));
    air.take(CubicMeters::new(2e-3));
    assert!(!air.drawn(&t) && (air.water().value() - 3e-3).abs() < 1e-12);
    t.settle(9.81 * DVec3::new(0.0, 0.98, 0.2));
    assert!(!air.drawn(&t), "its middle is dry");
}
