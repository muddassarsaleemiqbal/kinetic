//! The statistical tier against hand calculations, and its long time-skip against its live 10 Hz run.

mod blown;
mod soft;
mod view;
mod ways;

use kn_units::{
    Amps, Coulombs, CubicMeters, JoulesPerKelvin, JoulesPerKilogram, Kelvin, KilogramMetersSquared, Kilograms,
    KilogramsPerCubicMeter, KilogramsPerSecond, Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Newtons,
    Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters, Volts, WattsPerKelvin,
};

use crate::{
    Against, Archetype, Breach, Built, Drive, Driver, EngineMap, Limits, Puff, Ring, Rubbed, Soft, StatAgent,
    StatWorld, Stranded, Treads,
};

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
        tank: None,
        against: Against::Road,
        drive: Drive::Gears,
        wheels: KilogramMetersSquared::new(if heavy { 60.0 } else { 6.0 }),
        flywheel: KilogramMetersSquared::new(if heavy { 3.0 } else { 0.4 }),
        rolling: if heavy { 0.007 } else { 0.012 },
        slip: Some([0.5, 1.0].map(|share| Newtons::new(share * if heavy { 2.06e6 } else { 490e3 }))),
        treads: Some(Treads {
            wheels: if heavy { [6.0, 4.0] } else { [4.0, 2.0] },
            size: (if heavy { [0.3, 1.0] } else { [0.225, 0.76] }).map(Meters::new),
            presses: Pascals::new(if heavy { 800e3 } else { 300e3 }),
        }),
        drag_area: SquareMeters::new(if heavy { 6.0 } else { 1.0 }),
        built: Built::default(),
        radius: Meters::new(if heavy { 0.5 } else { 0.38 }),
        gears: [4.17, 2.34, 1.52, 1.14, 0.87, 0.69].iter().map(|g| g * axle).collect(),
        efficiency: 0.92,
        engine: willans(if heavy { 2_000.0 } else { 500.0 }),
        smoke: None,
        braking: MetersPerSecondSquared::new(6.0),
        length: Meters::new(if heavy { 16.0 } else { 5.5 }),
        heat_value: JoulesPerKilogram::new(LHV),
        charging: Amps::new(60.0),
        alternator: 0.55,
        bus: Volts::new(14.0),
        drawn: Amps::new(25.0),
        capacity: Coulombs::from_amp_hours(70.0),
        heating: JoulesPerKelvin::new(120e3),
        to_coolant: 0.3,
        cooling: (WattsPerKelvin::new(50.0), WattsPerKelvin::new(if heavy { 6_000.0 } else { 1_500.0 })),
        thermostat: Kelvin::new(363.15).unwrap(),
        limits: Limits::default(),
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
        rubbed: Rubbed::default(),
        puff: Puff::default(),
        wheel: Radians::new(0.0),
        gear: 0,
        stranded: Stranded::No,
        breach: Breach::default(),
        flooded: CubicMeters::new(0.0),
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

/// Two pickups on a flat 10 km ring at their 25 m/s for ten minutes, one with its battery half charged and one full.
/// By hand each needs `C_rr M g + ½ ρ C_D A v²` = 294.2 + 382.8 = 677.0 N, in top gear (ratio 2.574, engine at
/// 169.3 rad/s) 108.65 N·m at the wheels' side. The half-charged one's alternator gives its 60 A (25 A load, 35 A
/// into the battery) at 14 V and 55 %, 1,527 W from the shaft, 9.02 N·m more; the full one's regulator gives the 25 A
/// load alone, 3.76 N·m. Each burns `ω (τ + 30) / (0.42 × 42.8 MJ/kg)` over the 599.92 s its last step reaches.
/// The half-charged battery gains 35 A, the full one stays full. Each engine warms on 30 % of its fuel's heat
/// (17.9 kW) through its shut thermostat (50 W/K) toward 645 K, reaching its 90 °C thermostat after
/// `(C/UA) ln((T_∞ − T₀)/(T_∞ − 363.15))` = 532 s, and is held there. Tolerances 1e-6 relative.
#[test]
fn a_pickup_cruising_burns_what_its_road_load_and_alternator_ask() {
    let mut w = world(flat(10));
    w.add(agent(5, (0, 0), 0.0, 25.0, 50.0));
    let mut full = agent(6, (0, 1), 0.0, 25.0, 50.0);
    full.charge = Coulombs::from_amp_hours(70.0);
    w.add(full);
    let mut warming = None;
    for now in 1..=600 * 240 {
        w.tick(now);
        let a = w.agents()[0];
        if warming.is_none() && a.last >= 300 * 240 {
            warming = Some((seconds(a.last), a.engine.value()));
        }
    }
    let force = 0.012 * 2_500.0 * G + 0.5 * AIR * 1.0 * 625.0;
    let ratio = 0.69 * 3.73;
    let omega = 25.0 * ratio / 0.38;
    let torque = force * 0.38 / (ratio * 0.92);
    let alternator = |amps: f64| 14.0 * amps / 0.55 / omega;
    for (a, amps, gain) in [(w.agents()[0], 60.0, 35.0), (w.agents()[1], 25.0, 0.0)] {
        // Its phase leaves its last step short of 600 s: the time its state stands at.
        let t = seconds(a.last);
        let fuel = burn(omega, torque + alternator(amps)) * t;
        let burnt = 50.0 - a.fuel.value();
        assert!((burnt - fuel).abs() <= 1e-6 * fuel, "burnt {burnt} kg, by hand {fuel}");
        assert!((a.odometer.value() - 25.0 * t).abs() <= 1e-6 * 15_000.0, "ran {} m", a.odometer.value());
        assert_eq!(a.gear, 5);
        let start = if gain > 0.0 { Coulombs::from_amp_hours(35.0) } else { Coulombs::from_amp_hours(70.0) };
        let charge = start.value() + gain * t;
        assert!((a.charge.value() - charge).abs() <= 1e-6 * charge, "charge {} C, by hand {charge}", a.charge.value());
        assert!((a.engine.value() - 363.15).abs() <= 1e-6 * 363.15, "engine at {} K", a.engine.value());
    }
    let q = 0.3 * burn(omega, torque + alternator(60.0)) * LHV;
    let settle = 288.15 + q / 50.0;
    let (t, at) = warming.unwrap();
    let want = settle + (293.15 - settle) * libm::exp(-50.0 * t / 120e3);
    assert!((at - want).abs() <= 1e-6 * want, "warming {at} K at {t} s, by hand {want}");
    let reach = 120e3 / 50.0 * libm::log((settle - 293.15) / (settle - 363.15));
    println!("pickup: {torque:.2} + {:.2} N·m at {omega:.1} rad/s; thermostat after {reach:.0} s", alternator(60.0));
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

/// A pickup at 25 m/s on the flat with 50 g of fuel: it burns 1.391 g/s (as above, charging), so it runs dry after
/// 35.94 s and 899 m, then its driver lets it roll to a stop at its comfortable 1.5 m/s², 25²/3 = 208.3 m on: it
/// stands stranded 1,107 m from where it was, its engine's hours stopped and its engine cooling. Tolerance 0.5 % (the
/// step it runs dry in).
#[test]
fn a_pickup_that_runs_dry_rolls_to_a_stop() {
    let mut w = world(flat(10));
    w.add(agent(0, (0, 0), 0.0, 25.0, 0.05));
    for now in 1..=120 * 240 {
        w.tick(now);
    }
    let a = w.agents()[0];
    let (ratio, force) = (0.69 * 3.73, 0.012 * 2_500.0 * G + 0.5 * AIR * 625.0);
    let omega = 25.0 * ratio / 0.38;
    let dry = 0.05 / burn(omega, force * 0.38 / (ratio * 0.92) + 14.0 * 60.0 / 0.55 / omega);
    let want = 25.0 * dry + 25.0 * 25.0 / 3.0;
    assert_eq!((a.stranded, a.speed.value(), a.fuel.value()), (Stranded::NoFuel, 0.0, 0.0));
    assert!((a.at.value() - want).abs() <= 0.005 * want, "stopped at {} m, by hand {want}", a.at.value());
    assert!((a.hours.value() - dry).abs() < 0.2, "ran {} s", a.hours.value());
    assert!(a.engine.value() < 363.15 * 0.999);
}

/// How far it rolls from 25 m/s at its driver's comfortable 1.5 m/s², m.
const ROLLS: f64 = 625.0 / 3.0;

/// The dry pickup's twins, one with a dead alternator and one with a choked radiator. The first's 35 A h carry its 25 A load for
/// 5,040 s; its engine dies with them. The second warms on `0.3 × 1.391 g/s × 42.8 MJ/kg` = 17.9 kW: by
/// `C dT/dt = q − UA (T − T_air)`, 532 s from 20 °C to its thermostat's 90 °C with 50 W/K, then 907 s to the 129 °C its coolant boils at
/// with the 130 W/K left of its radiator. Each rolls to a stop and stands. Tolerance 0.5 %.
#[test]
fn a_dead_alternator_and_a_choked_radiator_stop_a_pickup_for_good() {
    let sound = vehicle(false);
    let dead = Archetype { charging: Amps::new(0.0), ..sound.clone() };
    let choked = Archetype { cooling: (sound.cooling.0, WattsPerKelvin::new(130.0)), ..sound.clone() };
    let ambient = Kelvin::new(288.15).unwrap();
    let mut w = StatWorld::new(flat(10), vec![dead, choked], KilogramsPerCubicMeter::new(AIR), ambient);
    w.add(agent(0, (0, 0), 0.0, 25.0, 50.0));
    w.add(agent(1, (1, 1), 0.0, 25.0, 50.0));
    for now in 1..=5_200 * 240 {
        w.tick(now);
    }
    let (ratio, force) = (0.69 * 3.73, 0.012 * 2_500.0 * G + 0.5 * AIR * 625.0);
    let omega = 25.0 * ratio / 0.38;
    let q = 0.3 * LHV * burn(omega, force * 0.38 / (ratio * 0.92) + 14.0 * 60.0 / 0.55 / omega);
    let warms = |ua: f64, from: f64, to: f64| {
        let settle = 288.15 + q / ua;
        120e3 / ua * ((settle - from) / (settle - to)).ln()
    };
    let boils = warms(50.0, 293.15, 363.15) + warms(130.0, 363.15, 402.15);
    for (a, why, ran) in [(w.agents()[0], Stranded::NoCharge, 5_040.0), (w.agents()[1], Stranded::Overheated, boils)] {
        assert_eq!((a.stranded, a.speed.value()), (why, 0.0));
        let went = 25.0 * ran + ROLLS;
        assert!((a.hours.value() - ran).abs() <= 0.005 * ran, "{why:?}: ran {} s, by hand {ran}", a.hours.value());
        assert!((a.odometer.value() - went).abs() <= 0.005 * went, "{why:?}: {} m, by hand {went}", a.odometer.value());
        assert!(a.fuel.value() > 40.0);
    }
}

/// A far vehicle's tyres and brakes wear by the work it does: the pickup at a steady 24.8 m/s on the level pulls
/// against the air alone, ½ × 1.225 × v² ≈ 375 N, through its driven tyres' 245 kN of slip stiffness, `F² / C` = 0.57 J a metre.
#[test]
fn a_far_vehicle_wears_its_treads_by_the_work_it_does() {
    let mut w = world(flat(50));
    w.add(agent(0, (0, 0), 0.0, 24.8, 60.0)).unwrap();
    // It has settled at its speed after a minute.
    let mut after = |seconds: u64, from: u64| {
        (from * 240 + 24..=seconds * 240).step_by(24).for_each(|now| w.tick(now));
        w.agents()[0]
    };
    let (from, a) = (after(60, 0), after(120, 60));
    let (run, v) = (a.odometer.value() - from.odometer.value(), a.speed.value());
    let pull = 0.5 * AIR * v * v;
    let want = pull * pull / 245e3 * run;
    let slid = a.rubbed.treads.value() - from.rubbed.treads.value();
    println!("{slid:.0} J of tread work in {run:.0} m, by hand {want:.0}; {:.0} J of brakes", a.rubbed.brakes.value());
    assert!((slid / want - 1.0).abs() < 0.02, "{slid} J, by hand {want}");
    assert!(a.rubbed.brakes.value() < 1.0, "it braked on the level: {:?}", a.rubbed);
}
