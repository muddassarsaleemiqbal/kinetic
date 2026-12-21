//! The statistical tier against hand calculations, and its long time-skip against its live 10 Hz run.

mod view;

use kn_units::{
    Amps, Coulombs, Kelvin, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, KilogramsPerSecond, Meters,
    MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Radians, RadiansPerSecond, Seconds, SquareMeters,
};

use crate::{Archetype, Driver, EngineMap, Ring, StatAgent, StatWorld, Stranded};

const G: f64 = 9.806_65;
const AIR: f64 = 1.225;
/// Diesel's lower heating value, J/kg, and the test engine's indicated efficiency and friction torque.
const LHV: f64 = 42.8e6;
const INDICATED: f64 = 0.42;
const FRICTION: f64 = 30.0;

/// A Willans-line engine map, `ṁ = ω (τ + τ_f) / (η_i LHV)` (Heywood, *Internal Combustion Engine Fundamentals*,
/// section 15.6, at a constant indicated efficiency), with `most` N·m from idle (75 rad/s) to the top (420 rad/s).
/// The flow is bilinear in speed and torque, so the map holds it exactly.
fn willans(most: f64) -> EngineMap {
    let speeds = [75.0, 200.0, 420.0];
    let flow = |w: f64, t: f64| KilogramsPerSecond::new(w * (t + FRICTION) / (INDICATED * LHV));
    let fuel: Vec<_> = speeds.iter().flat_map(|&w| [flow(w, 0.0), flow(w, most)]).collect();
    let speeds = speeds.map(RadiansPerSecond::new);
    EngineMap::new(&speeds, &[NewtonMeters::new(most); 3], 2, &fuel).unwrap()
}

/// The test engine's fuel flow at speed `w` and torque `t`, by hand.
fn burn(w: f64, t: f64) -> f64 {
    w * (t + FRICTION) / (INDICATED * LHV)
}

/// A 2,500 kg pickup (C_rr 0.012, C_D A 1.0 m², 0.38 m wheels, six gears on a 3.73 axle, η 0.92, 500 N·m) whose
/// driver wants 25 m/s; or, `heavy`, a 15,000 kg truck (C_rr 0.007, C_D A 6.0 m², 0.5 m wheels, 2,000 N·m) wanting
/// 22 m/s.
fn vehicle(heavy: bool) -> Archetype {
    let axle = if heavy { 4.1 } else { 3.73 };
    Archetype {
        mass: Kilograms::new(if heavy { 15_000.0 } else { 2_500.0 }),
        wheels: KilogramMetersSquared::new(if heavy { 60.0 } else { 6.0 }),
        flywheel: KilogramMetersSquared::new(if heavy { 3.0 } else { 0.4 }),
        rolling: if heavy { 0.007 } else { 0.012 },
        drag_area: SquareMeters::new(if heavy { 6.0 } else { 1.0 }),
        radius: Meters::new(if heavy { 0.5 } else { 0.38 }),
        gears: [4.17, 2.34, 1.52, 1.14, 0.87, 0.69].iter().map(|g| g * axle).collect(),
        efficiency: 0.92,
        engine: willans(if heavy { 2_000.0 } else { 500.0 }),
        braking: MetersPerSecondSquared::new(6.0),
        length: Meters::new(if heavy { 16.0 } else { 5.5 }),
        charging: Amps::new(60.0),
        drawn: Amps::new(25.0),
        capacity: Coulombs::from_amp_hours(70.0),
        running_at: Kelvin::new(363.15).unwrap(),
        warming: Seconds::new(300.0),
        driver: Driver {
            desired: MetersPerSecond::new(if heavy { 22.0 } else { 25.0 }),
            headway: Seconds::new(1.5),
            standstill: Meters::new(2.0),
            accel: MetersPerSecondSquared::new(1.0),
            brake: MetersPerSecondSquared::new(1.5),
        },
    }
}

/// A vehicle of archetype `kind` in `lane` at `at` metres, at `speed`, with `fuel` kg.
fn agent(id: u32, (kind, lane): (u32, u32), at: f64, speed: f64, fuel: f64) -> StatAgent {
    StatAgent {
        id,
        archetype: kind,
        lane,
        at: Meters::new(at),
        speed: MetersPerSecond::new(speed),
        fuel: Kilograms::new(fuel),
        charge: Coulombs::from_amp_hours(35.0),
        engine: Kelvin::new(293.15).unwrap(),
        odometer: Meters::new(0.0),
        hours: Seconds::new(0.0),
        wheel: Radians::new(0.0),
        gear: 0,
        stranded: Stranded::No,
        last: 0,
    }
}

fn world(ring: Ring) -> StatWorld {
    StatWorld::new(
        ring,
        vec![vehicle(false), vehicle(true)],
        KilogramsPerCubicMeter::new(AIR),
        Kelvin::new(288.15).unwrap(),
    )
}

/// A flat ring of `km` kilometres.
fn flat(km: usize) -> Ring {
    Ring::new(Meters::new(100.0), &vec![Meters::new(0.0); km * 10]).unwrap()
}

/// A master tick in seconds.
fn seconds(tick: u64) -> f64 {
    f64::from(u32::try_from(tick).unwrap()) / 240.0
}

/// The pickup alone on a flat 10 km ring at its 25 m/s for ten minutes. By hand it needs
/// `C_rr M g + ½ ρ C_D A v²` = 294.2 + 382.8 = 677.0 N, in top gear (ratio 2.574, engine at 169.3 rad/s) a torque
/// of 108.7 N·m, so it burns `ω (τ + 30) / (0.42 × 42.8 MJ/kg)` = 1.3060 g/s, 0.7835 kg over the 599.92 s its last step
/// reaches, and 15 km. Its battery gains 35 A, and its engine warms toward 90 °C with its 300 s constant:
/// 20 + 70 (1 − e^(−t/300)) °C.
/// Tolerances 1e-6 relative (the steps are exact at steady speed).
#[test]
fn a_pickup_cruising_burns_what_its_road_load_asks() {
    let mut w = world(flat(10));
    w.add(agent(5, (0, 0), 0.0, 25.0, 50.0));
    for now in 1..=600 * 240 {
        w.tick(now);
    }
    let a = w.agents()[0];
    // Its phase (5 of 24) leaves its last step at tick 143,981: the time its state stands at.
    let t = seconds(a.last);
    assert!((t - 599.920_833).abs() < 1e-6);
    let force = 0.012 * 2_500.0 * G + 0.5 * AIR * 1.0 * 625.0;
    let ratio = 0.69 * 3.73;
    let omega = 25.0 * ratio / 0.38;
    let torque = force * 0.38 / (ratio * 0.92);
    let fuel = burn(omega, torque) * t;
    assert!(
        ((50.0 - a.fuel.value()) - fuel).abs() <= 1e-6 * fuel,
        "burnt {} kg, by hand {fuel}",
        50.0 - a.fuel.value()
    );
    assert!((a.odometer.value() - 25.0 * t).abs() <= 1e-6 * 15_000.0, "ran {} m", a.odometer.value());
    assert_eq!(a.gear, 5);
    let charge = Coulombs::from_amp_hours(35.0).value() + 35.0 * t;
    assert!((a.charge.value() - charge).abs() <= 1e-6 * charge);
    let warm = 293.15 + 70.0 * (1.0 - libm::exp(-t / 300.0));
    assert!((a.engine.value() - warm).abs() <= 1e-6 * warm);
    println!("pickup: {fuel:.4} kg in 600 s, {torque:.1} N·m at {omega:.1} rad/s");
}

/// A hilly 12 km ring: a profile of rolling hills (heights 30 sin(2πs/3 km) + 12 sin(2πs/800 m), m, every 100 m;
/// steepest about 15 %).
fn hills() -> Ring {
    let heights: Vec<_> = (0..120)
        .map(|k| {
            let s = f64::from(k) * 100.0;
            let tau = core::f64::consts::TAU;
            Meters::new(30.0 * libm::sin(tau * s / 3_000.0) + 12.0 * libm::sin(tau * s / 800.0))
        })
        .collect();
    Ring::new(Meters::new(100.0), &heights).unwrap()
}

/// 100 vehicles on the hilly ring for half an hour, pickups in one lane 160 m apart and trucks in the other 480 m
/// apart: live at 10 Hz on the master clock against the same half hour skipped in 10 s steps (LOD-18's parity,
/// `lod-systems.md` §6). Their total fuel and distance agree within 0.5 %; nobody comes within the 2 m a driver
/// stands off of the vehicle ahead; and two minutes run twice give the same hash.
#[test]
fn half_an_hour_skipped_matches_half_an_hour_lived() {
    let fill = |w: &mut StatWorld| {
        for k in 0..100u32 {
            let truck = k % 4 == 3;
            let at = if truck { f64::from(k / 4) * 480.0 } else { f64::from(k - k / 4) * 160.0 };
            w.add(agent(k, (u32::from(truck), u32::from(truck)), at, if truck { 20.0 } else { 24.0 }, 80.0));
        }
    };
    let total = |w: &StatWorld| {
        let a = w.agents();
        (a.iter().map(|x| 80.0 - x.fuel.value()).sum::<f64>(), a.iter().map(|x| x.odometer.value()).sum::<f64>())
    };
    let live = |seconds: u64| {
        let mut w = world(hills());
        fill(&mut w);
        let mut tightest = f64::MAX;
        for now in 1..=seconds * 240 {
            w.tick(now);
            if now % 2_400 == 0 {
                tightest = tightest.min(gaps(&w));
            }
        }
        (w, tightest)
    };
    assert_eq!(live(120).0.hash(), live(120).0.hash(), "the same two minutes twice");
    let (lived, tightest) = live(1_800);
    let mut skipped = world(hills());
    fill(&mut skipped);
    skipped.skip(180, 2_400);
    let ((fuel, run), (fuel_skip, run_skip)) = (total(&lived), total(&skipped));
    println!(
        "live {fuel:.3} kg over {:.1} km, skipped {fuel_skip:.3} kg over {:.1} km; tightest gap {tightest:.1} m",
        run / 1e3,
        run_skip / 1e3
    );
    assert!((fuel_skip - fuel).abs() <= 0.005 * fuel, "fuel {fuel_skip} kg skipped, {fuel} kg live");
    assert!((run_skip - run).abs() <= 0.005 * run, "distance {run_skip} m skipped, {run} m live");
    assert!(tightest > 2.0 && gaps(&skipped) > 2.0, "a gap closed: {tightest} m");
}

/// The smallest bumper-to-bumper gap between neighbours in a lane.
fn gaps(w: &StatWorld) -> f64 {
    let a = w.agents();
    let length = w.ring().length().value();
    let mut least = f64::MAX;
    for lane in 0..2 {
        let mut here: Vec<_> = a.iter().filter(|x| x.lane == lane).collect();
        here.sort_by(|p, q| p.at.value().total_cmp(&q.at.value()));
        for (k, x) in here.iter().enumerate() {
            let next = here[(k + 1) % here.len()];
            let len = if lane == 1 { 16.0 } else { 5.5 };
            least = least.min((next.at.value() - x.at.value()).rem_euclid(length) - len);
        }
    }
    least
}

/// A pickup whose driver wants only 10 m/s leads five that want 25 m/s round a flat 5 km ring, 100 m apart. After ten
/// minutes the five follow at its 10 m/s, each at the Intelligent Driver Model's equilibrium gap
/// `s* / √(1 − (v/v₀)⁴)` = (2 + 10 × 1.5) / √(1 − 0.4⁴) = 17.22 m (Treiber et al. 2000). Tolerance 1 %. Skipped
/// through the same ten minutes in 10 s steps, the queue forms with no gap closed below the 2 m standstill.
#[test]
fn a_queue_settles_at_its_drivers_gap() {
    let slow =
        Archetype { driver: Driver { desired: MetersPerSecond::new(10.0), ..vehicle(false).driver }, ..vehicle(false) };
    let ring = flat(5);
    let queue = || {
        let kinds = vec![vehicle(false), vehicle(true), slow.clone()];
        let mut w = StatWorld::new(ring.clone(), kinds, KilogramsPerCubicMeter::new(AIR), Kelvin::new(288.15).unwrap());
        w.add(agent(0, (2, 0), 0.0, 10.0, 50.0));
        for k in 1..=5u32 {
            w.add(agent(k, (0, 0), 5_000.0 - 100.0 * f64::from(k), 20.0, 50.0));
        }
        w
    };
    let mut w = queue();
    for now in 1..=600 * 240 {
        w.tick(now);
    }
    // Skipped in 10 s steps, the queue forms without anyone running into the vehicle ahead.
    let mut skipped = queue();
    skipped.skip(60, 2_400);
    for (k, x) in skipped.agents().iter().enumerate().skip(1) {
        let gap = (skipped.agents()[k - 1].at.value() - x.at.value()).rem_euclid(5_000.0) - 5.5;
        assert!(gap > 2.0 && (x.speed.value() - 10.0).abs() < 0.1, "skipped: gap {gap} m at {} m/s", x.speed.value());
    }
    let a = w.agents();
    let want = 17.0 / libm::sqrt(1.0 - libm::pow(0.4, 4.0));
    // Each where it is at the last tick: they step on different ticks.
    let at = |x: &StatAgent| x.at.value() + x.speed.value() * (600.0 - seconds(x.last));
    for k in 1..=5 {
        let gap = (at(&a[k - 1]) - at(&a[k])).rem_euclid(5_000.0) - 5.5;
        assert!((gap - want).abs() <= 0.01 * want, "gap {gap} m behind {}, the model's {want}", k - 1);
        assert!((a[k].speed.value() - 10.0).abs() <= 0.01 * 10.0, "speed {}", a[k].speed.value());
    }
}

/// A pickup at 25 m/s on the flat with 50 g of fuel: it burns 1.306 g/s (as above), so it runs dry after 38.28 s and
/// 957 m, then its driver lets it roll to a stop at its comfortable 1.5 m/s², 25²/3 = 208.3 m on: it stands stranded
/// 1,165 m from where it was, its engine's hours stopped and its engine cooling. Tolerance 0.5 % (the step it runs dry
/// in).
#[test]
fn a_pickup_that_runs_dry_rolls_to_a_stop() {
    let mut w = world(flat(10));
    w.add(agent(0, (0, 0), 0.0, 25.0, 0.05));
    for now in 1..=120 * 240 {
        w.tick(now);
    }
    let a = w.agents()[0];
    let dry = 0.05 / 1.306_02e-3;
    let want = 25.0 * dry + 25.0 * 25.0 / 3.0;
    assert_eq!((a.stranded, a.speed.value(), a.fuel.value()), (Stranded::NoFuel, 0.0, 0.0));
    assert!((a.at.value() - want).abs() <= 0.005 * want, "stopped at {} m, by hand {want}", a.at.value());
    assert!((a.hours.value() - dry).abs() < 0.2, "ran {} s", a.hours.value());
    assert!(a.engine.value() < 363.15 * 0.999);
}
