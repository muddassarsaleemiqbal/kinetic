//! A diesel's and a petrol engine's fuel systems, alone and feeding an engine from a tank that tilts.

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_net_core::Settings;
use kn_net_fluid::DIESEL;
use kn_storage::tank::{Shape, Tank, TankSpec};

use super::*;
use crate::tank_air::{Outside, TankAir};

const DT: f64 = 1.0 / 240.0;
/// Steps in a second.
const SECOND: u32 = 240;
const RATED: f64 = 2_200.0 * PI / 30.0;
/// The most a 4.5 L four burns, kg/s.
const MOST: f64 = 6.5e-3;

struct Bench {
    net: Network<f64>,
    fuel: FuelSystem,
    inputs: FuelInputs,
    taken: f64,
}

impl Bench {
    fn new(electric: bool) -> Self {
        let mut net = Network::<f64>::new(Settings::default());
        let spec =
            FuelSpec::diesel(KilogramsPerSecond::new(MOST), RadiansPerSecond::new(RATED), DIESEL, electric, false);
        let fuel = FuelSystem::lay(&mut net, &spec, DIESEL);
        let warm = Kelvin::from_celsius(30.0).unwrap();
        let inputs = FuelInputs {
            omega: RATED,
            asked: MOST,
            key: true,
            primer: 0.0,
            starved: false,
            water: false,
            tank: Pascals::ZERO,
            fuel: warm,
        };
        Self { net, fuel, inputs, taken: 0.0 }
    }

    /// Runs for `steps`; the supply at the end.
    fn run(&mut self, steps: u32) -> f64 {
        for _ in 0..steps {
            self.taken += self.fuel.drive(&mut self.net, &self.inputs, Seconds::new(DT)).value();
            assert!(self.net.step(Seconds::new(DT)).unwrap().converged);
        }
        self.fuel.supply(&self.net)
    }
}

/// Sound, it holds its rail at its setting at full load and takes from the tank what the engine burns. A filter eight
/// tenths clogged still feeds it, one ninety-eight hundredths clogged does not, nor does a strainer full of rags or a dead lift
/// pump, while the same filter does for an engine at a tenth of its load.
#[test]
fn it_gives_what_it_can_draw() {
    let mut b = Bench::new(true);
    assert!(b.run(3 * SECOND) > 0.99, "{:?}", b.fuel);
    let before = b.taken;
    b.run(10 * SECOND);
    let burnt = 10.0 * MOST / DIESEL.density.value();
    assert!(((b.taken - before) / burnt - 1.0).abs() < 0.03, "{} {burnt}", b.taken - before);
    let with = |change: fn(&mut Bench)| {
        let mut b = Bench::new(true);
        change(&mut b);
        b.run(10 * SECOND)
    };
    let dirty = with(|b| b.fuel.faults.clogged = 0.80);
    let (choked, light) = (
        with(|b| b.fuel.faults.clogged = 0.98),
        with(|b| (b.fuel.faults.clogged, b.inputs.asked) = (0.98, 0.1 * MOST)),
    );
    let (rags, dead) = (with(|b| b.fuel.faults.blocked = 0.97), with(|b| b.fuel.faults.lift = false));
    assert!(
        dirty > 0.97 && light > 0.95 && choked < 0.5 && rags < 0.8 && dead <= 0.0,
        "{dirty} {light} {choked} {rags} {dead}"
    );
}

/// Cranking at 200 rpm fills a flat rail before the first injection, in a second or so. Summer diesel runs at −5 °C and
/// waxes the filter shut at −11.
#[test]
fn a_start_waits_for_the_rail_and_wax_shuts_the_filter() {
    let mut b = Bench::new(false);
    (b.inputs.omega, b.inputs.asked) = (200.0 * PI / 30.0, 0.1 * MOST);
    let mut waited = 0.0;
    while b.run(1) <= 0.0 {
        waited += DT;
        assert!(waited < 2.0, "{:?}", b.fuel);
    }
    assert!((0.3..1.6).contains(&waited), "{waited}");
    let cold = |c: f64| {
        let mut b = Bench::new(true);
        b.inputs.fuel = Kelvin::from_celsius(c).unwrap();
        b.run(10 * SECOND)
    };
    assert!(cold(-5.0) > 0.99 && cold(-11.0) < 0.6, "{} {}", cold(-5.0), cold(-11.0));
}

/// Run dry, the engine goes on for as long as the line and the filter hold fuel, then stops. With the tank filled again it
/// does not start: the crank turns the lift pump too slowly to drive the air out. A hand on the primer, or an electric
/// pump with the key on, clears it in a few minutes.
#[test]
fn a_dry_tank_leaves_air_that_has_to_be_bled() {
    let mut b = Bench::new(false);
    b.run(3 * SECOND);
    b.inputs.starved = true;
    let mut lasted = 0.0;
    while b.run(1) > 0.2 {
        lasted += DT;
        assert!(lasted < 120.0);
    }
    b.run(30 * SECOND);
    (b.inputs.starved, b.inputs.omega, b.inputs.asked) = (false, 0.0, 0.0);
    let hand = |primer: f64, b: &mut Bench| {
        b.inputs.primer = primer;
        b.run(180 * SECOND);
        b.fuel.air()[1]
    };
    let idle = hand(0.0, &mut b);
    let primed = hand(1.0, &mut b);
    assert!((2.0..60.0).contains(&lasted) && idle > 0.5 && primed < 0.05, "{lasted} {idle} {primed}");
    (b.inputs.primer, b.inputs.omega, b.inputs.asked) = (0.0, 200.0 * PI / 30.0, 0.1 * MOST);
    assert!(b.run(3 * SECOND) > 0.4);
}

/// A tractor's low tank on a side slope: level, its pick-up is in the fuel; on 25° it is not, the engine starves within the
/// line's volume and stands. Its tank gives exactly what the system took.
#[test]
fn a_low_tank_on_a_slope_stops_the_engine() {
    let spec = TankSpec {
        shape: Shape::Box,
        walls: 0,
        size: DVec3::new(0.9, 0.5, 0.5),
        density: 835.0,
        baffles: 1,
        pickup: DVec3::new(0.0, -0.24, 0.2),
    };
    let mut tank = Tank::new(spec, CubicMeters::new(0.020));
    let mut b = Bench::new(true);
    let mut run = |tilt: f64, seconds: u32, b: &mut Bench| {
        let f = DVec3::new(0.0, 9.81 * tilt.to_radians().cos(), 9.81 * tilt.to_radians().sin());
        for _ in 0..seconds {
            tank.settle(f);
            b.inputs.starved = tank.starved();
            let before = b.taken;
            b.run(SECOND);
            tank.set_liquid(CubicMeters::new(tank.liquid().value() - (b.taken - before)));
        }
        b.fuel.supply(&b.net)
    };
    let (level, steep) = (run(0.0, 10, &mut b), run(25.0, 60, &mut b));
    assert!(level > 0.99 && steep < 0.1, "{level} {steep}");
    assert!((tank.liquid().value() - (0.020 - b.taken)).abs() < 1e-9);
}

/// A petrol engine's injectors sit on their pump's own pressure: at full load they have it, behind a filter nineteen
/// twentieths clogged they do not, and with the pump dead there is none. Air reaches them as so much less fuel.
#[test]
fn port_injectors_live_on_the_pump() {
    let run = |change: fn(&mut Bench)| {
        let mut b = Bench::new(true);
        let spec = FuelSpec::petrol(KilogramsPerSecond::new(MOST), RadiansPerSecond::new(RATED), DIESEL);
        b.net = Network::<f64>::new(Settings::default());
        b.fuel = FuelSystem::lay(&mut b.net, &spec, DIESEL);
        change(&mut b);
        b.run(40 * SECOND)
    };
    let (sound, choked) = (run(|_| ()), run(|b| b.fuel.faults.clogged = 0.95));
    let (dead, dry) = (run(|b| b.fuel.faults.lift = false), run(|b| b.inputs.starved = true));
    assert!(sound > 0.99 && (0.3..0.95).contains(&choked) && dead < 0.05 && dry < 0.2, "{sound} {choked} {dead} {dry}");
}

/// A tank whose cap has blocked: 60 L drawn from 160 L of a 200 L tank leave the 40 L of air at 0.4 of an atmosphere, and the lift
/// pump's 0.6 bar with nothing to spare; the engine fades. Its cap opened, it has its fuel again. With a sound cap the vacuum
/// never passes the valve's 0.03 bar.
#[test]
fn a_blocked_cap_starves_the_engine() {
    let size = DVec3::new(0.8, 0.5, 0.5);
    let spec =
        TankSpec { shape: Shape::Box, walls: 0, size, density: 835.0, baffles: 1, pickup: DVec3::new(0.0, -0.24, 0.0) };
    let warm = Kelvin::from_celsius(20.0).unwrap();
    let outside = Outside { pressure: Pascals::new(101_325.0), temperature: warm, humidity: 0.6 };
    let run = |blocked: bool| {
        let mut tank = Tank::new(spec, CubicMeters::new(0.160));
        let mut air = TankAir::new(&tank, &outside);
        air.blocked = blocked;
        let mut b = Bench::new(true);
        let mut lost = None;
        // Drawn down by the engine at ten times its rate, so that hours go by in minutes.
        for s in 0..900 {
            let before = b.taken;
            let supply = b.run(SECOND);
            tank.set_liquid(CubicMeters::new(tank.liquid().value() - 10.0 * (b.taken - before)));
            air.step(&tank, &outside, warm, Seconds::new(10.0));
            b.inputs.tank = air.gauge();
            if supply < 0.7 && lost.is_none() {
                lost = Some((s, tank.liquid().value(), air.gauge().value()));
            }
        }
        (lost, b, air, tank)
    };
    let (sound, _, air, tank) = run(false);
    assert!(sound.is_none() && (air.gauge().value() + 3e3).abs() < 1e-6, "{sound:?} {air:?}");
    assert!(tank.liquid().value() < 0.10);
    let (lost, mut b, mut air, tank) = run(true);
    println!("blocked: {lost:?}");
    let (_, left, vacuum) = lost.unwrap();
    assert!((0.09..0.14).contains(&left) && (-65e3..-35e3).contains(&vacuum), "{left} {vacuum}");
    // The vacuum is the drawn-down air's: p V holds.
    let kept = (101_325.0 + air.gauge().value()) * (0.2 - tank.liquid().value());
    assert!((kept / (101_325.0 * 0.04) - 1.0).abs() < 1e-3, "{kept}");
    air.open(&tank, &outside);
    b.inputs.tank = air.gauge();
    assert!(b.run(5 * SECOND) > 0.99);
}

/// Half a litre of water under the fuel: the pick-up draws it, the bowl holds what it can and the light comes on, then it goes through
/// and the engine stumbles. Every drop is in the tank, the line, the bowl or burnt past. Frozen, a bowl of it shuts the filter.
#[test]
fn water_fills_the_bowl_and_then_goes_through() {
    let run = |litres: f64, celsius: f64, drains: bool| {
        let mut b = Bench::new(true);
        let mut left = 1e-3 * litres;
        let mut worst: f64 = 1.0;
        for step in 0..60 * SECOND {
            b.inputs.water = left > 0.0;
            let supply = b.run(1);
            left -= b.fuel.water().0.value();
            if step > 3 * SECOND {
                worst = worst.min(supply);
            }
            if drains && b.fuel.bowl_filled() > 0.5 {
                b.fuel.drain();
            }
        }
        b.inputs.fuel = Kelvin::from_celsius(celsius).unwrap();
        let after = b.run(20 * SECOND);
        (worst, b.fuel.bowl_filled(), after)
    };
    let (little, half, after) = run(0.08, 30.0, false);
    println!("80 mL: least supply {little:.2}, bowl {half:.2}, after {after:.2}");
    assert!(little > 0.99 && (0.4..0.7).contains(&half) && after > 0.99);
    let (stumbles, full, after) = run(0.5, 30.0, false);
    println!("500 mL: least supply {stumbles:.2}, bowl {full:.2}, after {after:.2}");
    assert!(stumbles < 0.3 && full > 0.99 && after > 0.99);
    let (tended, ..) = run(0.5, 30.0, true);
    assert!(tended > 0.99, "{tended}");
    let (_, _, iced) = run(0.5, -3.0, false);
    println!("iced: {iced:.2}");
    assert!(iced < 0.6);
}
