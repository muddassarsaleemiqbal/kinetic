//! Trains, ships and aircraft against hand calculations.

use kn_units::{
    CubicMeters, CubicMetersPerSecond, Kelvin, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter,
    KilogramsPerSecond, Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Newtons, RadiansPerSecond,
    Seconds, SquareMeters,
};

use super::{AIR, G, INDICATED, LHV, agent, flat, vehicle};
use crate::{
    Against, Archetype, Breach, Drive, Driver, EngineMap, HullDrag, Limits, Ring, Route, Screw, StatAgent, StatWorld,
    Stranded,
};

/// A Willans-line engine with `most` N·m between two speeds (rad/s) and `friction` N·m; its flow, by hand, is
/// `ω (τ + friction) / (0.42 × 42.8 MJ/kg)`.
pub(super) fn engine((low, high): (f64, f64), most: f64, friction: f64) -> EngineMap {
    let flow = |w: f64, t: f64| KilogramsPerSecond::new(w * (t + friction) / (INDICATED * LHV));
    let fuel = [flow(low, 0.0), flow(low, most), flow(high, 0.0), flow(high, most)];
    EngineMap::new(&[low, high].map(RadiansPerSecond::new), &[NewtonMeters::new(most); 2], 2, &fuel).unwrap()
}

/// A vehicle of `mass`, wanting `speed` with these comfortable accelerations, with nothing electrical and nothing but
/// what `against` says to hold it back.
pub(super) fn mover(
    mass: f64,
    (speed, accel, brake): (f64, f64, f64),
    against: Against,
    drive: Drive,
    map: EngineMap,
) -> Archetype {
    Archetype {
        mass: Kilograms::new(mass),
        wheels: KilogramMetersSquared::new(0.0),
        rolling: 0.0,
        slip: None,
        treads: None,
        drag_area: SquareMeters::new(0.0),
        gears: Vec::new(),
        engine: map,
        charging: kn_units::Amps::new(0.0),
        drawn: kn_units::Amps::new(0.0),
        // Cooling for any engine.
        cooling: (vehicle(false).cooling.0, kn_units::WattsPerKelvin::new(1e6)),
        against,
        drive,
        driver: Driver {
            desired: MetersPerSecond::new(speed),
            headway: Seconds::new(30.0),
            standstill: Meters::new(5.0),
            accel: MetersPerSecondSquared::new(accel),
            brake: MetersPerSecondSquared::new(brake),
        },
        ..vehicle(false)
    }
}

/// A 5,000 t train 800 m long: the modified Davis equation (AREMA, *Manual for Railway Engineering*, ch. 16) for a
/// hundred cars of 27.5 short tons an axle, `(0.6 + 20/27.5) lb/ton`, `0.01 lb/ton` a mile an hour, and 0.07 lb a car
/// for a mile an hour squared, comes to 0.000 664 of its weight, 1.118e-5 of it for each m/s, and 2.54 m² of drag area
/// a car. Its engines give 60 kN·m between them, governed at 40 to 110 rad/s in eight notches, 85 % of it at the rail,
/// where its wheels grip 800 kN.
pub(super) fn train() -> Archetype {
    let notches = (0..8).map(|k| RadiansPerSecond::new(40.0 + 10.0 * f64::from(k))).collect();
    let map = engine((30.0, 110.0), 60e3, 2e3);
    let against = Against::Track { rising: 1.118e-5 };
    let drive = Drive::Motors { notches, grip: Newtons::new(800e3) };
    Archetype {
        rolling: 0.000_664,
        drag_area: SquareMeters::new(254.0),
        efficiency: 0.85,
        length: Meters::new(800.0),
        braking: MetersPerSecondSquared::new(1.0),
        ..mover(5e6, (20.0, 0.1, 0.3), against, drive, map)
    }
}

/// `a + b J + c J²`.
fn parabola([a, b, c]: [f64; 3], j: f64) -> f64 {
    a + b * j + c * j * j
}

/// A screw of `diameter` m whose `K_T` and `K_Q` are these parabolas, kept at a thousand places up to its thrust's end.
pub(super) fn screw(diameter: f64, thrust: [f64; 3], torque: [f64; 3]) -> Screw {
    let [a, b, c] = thrust;
    let step = (-b - libm::sqrt(b * b - 4.0 * a * c)) / (2.0 * c) / 1_000.0;
    let at = |k: i32| (parabola(thrust, step * f64::from(k)), parabola(torque, step * f64::from(k)));
    Screw::new(Meters::new(diameter), step, &(0..=1_000).map(at).collect::<Vec<_>>()).unwrap()
}

/// A world of `kind` alone on `ring`, in `medium` kg/m³, its signals' blocks `block` m long.
pub(super) fn alone(kind: Archetype, ring: Ring, medium: f64, block: Option<f64>) -> StatWorld {
    let cool = Kelvin::new(288.15).unwrap();
    let mut w = StatWorld::new(flat(1), vec![vehicle(false), kind], KilogramsPerCubicMeter::new(AIR), cool);
    let route = Route {
        ring,
        medium: KilogramsPerCubicMeter::new(medium),
        ambient: cool,
        block: block.map(Meters::new),
        soft: Vec::new(),
        blows: Vec::new(),
    };
    assert!(w.lay(route, 7..9), "lanes 7 and 8 were free");
    w
}

/// The train at its 20 m/s on the level: 49.03 MN of weight at `0.000 664 + 1.118e-5 × 20` is 43.5 kN, its drag
/// `½ × 1.225 × 254 × 20²` 62.2 kN; at 85 % that is 2.49 MW, which 60 kN·m gives from 41.5 rad/s, so its driver holds
/// the second notch, 50 rad/s, at 49.8 kN·m. Its fuel over ten minutes is that by hand to 1e-6.
///
/// On a 20 km ring with one hill 600 m long and 6 m high, the climb of its 800 m going on by 300 m is the mean of its
/// height's change over a hundred thousand places along it, to 1e-6 m.
#[test]
fn a_train_burns_what_its_resistance_asks_and_weighs_along_its_length() {
    let mut w = alone(train(), flat(20), AIR, Some(1_000.0));
    w.add(agent(0, (1, 7), 0.0, 20.0, 5e3)).unwrap();
    for now in 1..=600 * 240 {
        w.tick(now);
    }
    let force = 5e6 * G * (0.000_664 + 1.118e-5 * 20.0) + 0.5 * AIR * 254.0 * 400.0;
    let torque = force * 20.0 / 0.85 / 50.0;
    let fuel = 50.0 * (torque + 2e3) / (INDICATED * LHV) * 600.0;
    let a = w.agents()[0];
    let burnt = 5e3 - a.fuel.value();
    println!("train: {:.1} kN, notch {}, {burnt:.2} kg in ten minutes", force / 1e3, a.gear + 1);
    assert!((burnt - fuel).abs() <= 1e-6 * fuel && a.gear == 1, "{burnt} kg in notch {}, by hand {fuel}", a.gear + 1);
    assert!((a.odometer.value() - 12_000.0).abs() < 1e-3, "ran {}", a.odometer.value());

    let mut heights = vec![Meters::new(0.0); 200];
    for (k, h) in [(50, 2.0), (51, 4.0), (52, 6.0), (53, 4.0), (54, 2.0)] {
        heights[k] = Meters::new(h);
    }
    let ring = Ring::new(Meters::new(100.0), &heights).unwrap();
    for from in [5_050.0, 5_420.0, 100.0, 19_900.0] {
        let n = 100_000;
        let mean: f64 = (0..n)
            .map(|k| {
                let back = from - 800.0 * (f64::from(k) + 0.5) / f64::from(n);
                ring.height(Meters::new(back + 300.0)).value() - ring.height(Meters::new(back)).value()
            })
            .sum::<f64>()
            / f64::from(n);
        let climb = ring.climb(from, 300.0, 800.0);
        assert!((climb - mean).abs() < 1e-6, "from {from}: climbs {climb}, mean {mean}");
    }
}

/// A train out of fuel stops on a signalled line with its tail 5,400 m or so round, in the block that starts at 5 km.
/// The one behind, 3 km back at 20 m/s, comes to a stand its 5 m short of that block's signal, braking on its
/// comfortable 0.3 m/s² and no more (to 2 %), live or skipped in 10 s steps.
#[test]
fn a_train_stops_at_the_signal_of_a_block_another_stands_in() {
    let line = || {
        let mut w = alone(train(), flat(20), AIR, Some(1_000.0));
        w.add(agent(0, (1, 7), 5_600.0, 20.0, 1e-3)).unwrap();
        w.add(agent(1, (1, 7), 2_000.0, 20.0, 5e3)).unwrap();
        w
    };
    let mut live = line();
    let (mut hardest, mut before) = (0.0_f64, 20.0);
    for now in 1..=600 * 240 {
        live.tick(now);
        if now % 24 == 1 {
            let v = live.agents()[1].speed.value();
            hardest = hardest.max((before - v) / 0.1);
            before = v;
        }
    }
    let mut skipped = line();
    skipped.skip(60, 2_400);
    for (how, w) in [("live", &live), ("skipped", &skipped)] {
        let (stood, behind) = (w.agents()[0], w.agents()[1]);
        let tail = stood.at.value() - 800.0;
        assert!((5_000.0..6_000.0).contains(&tail) && stood.stranded == Stranded::NoFuel, "{how}: its tail at {tail}");
        println!("{how}: tail at {tail:.1} m; the next stands at {:.3} m", behind.at.value());
        assert!((behind.at.value() - 4_995.0).abs() < 0.2, "{how}: it stands at {}", behind.at.value());
    }
    println!("hardest braking {hardest:.4} m/s²");
    assert!(hardest < 0.3 * 1.02, "it braked at {hardest} m/s²");
}

/// A ship at 7 m/s whose hull resists 400 kN there. Its screw's thrust is that over `1 − t`, 500 kN, at the turns where
/// `ρ n² D⁴ K_T(J)` with `J = 0.7 × 7 / (6 n)` is so, found here by halving; its torque there, through a shaft line that
/// keeps 98 %, is its slow engine's, direct. Its fuel over an hour is that by hand to 1e-6.
///
/// With an engine too small for it, it slows to where the most torque that engine has holds its shaft: there its thrust
/// is its resistance and its torque the engine's most, each to 0.1 %.
#[test]
fn a_ship_burns_what_its_screw_asks() {
    let mut screw = screw(6.0, [0.35, -0.25, -0.15], [0.045, -0.02, -0.02]);
    (screw.wake, screw.deduction) = (0.3, 0.2);
    let resists = |v: f64| 400e3 * v * v / 49.0;
    let steps: Vec<_> = (0..=10).map(|k| Newtons::new(resists(f64::from(k)))).collect();
    let ship = |most: f64| {
        let hull = HullDrag::new(MetersPerSecond::new(1.0), &steps).unwrap();
        let against = Against::Water { hull, carried: Kilograms::new(1e6) };
        let kind = mover(2e7, (7.0, 0.02, 0.02), against, Drive::Screw(screw.clone()), engine((3.0, 14.0), most, 3e4));
        Archetype { efficiency: 0.98, length: Meters::new(150.0), ..kind }
    };
    let (rho, d) = (1_025.0, 6.0_f64);
    let loads = |n: f64, v: f64| {
        let j = 0.7 * v / (n * d);
        let (thrust, torque) = (parabola([0.35, -0.25, -0.15], j), parabola([0.045, -0.02, -0.02], j));
        (rho * n * n * d.powi(4) * thrust * 0.8, rho * n * n * d.powi(5) * torque)
    };
    let mut w = alone(ship(1.5e6), flat(50), rho, None);
    w.add(agent(0, (1, 8), 0.0, 7.0, 1e5)).unwrap();
    for now in 1..=3_600 * 240 {
        w.tick(now);
    }
    let (mut low, mut high) = (0.8, 3.0);
    for _ in 0..60 {
        let n = 0.5 * (low + high);
        if loads(n, 7.0).0 < 400e3 { low = n } else { high = n }
    }
    let torque = loads(low, 7.0).1 / 0.98;
    let fuel = low * core::f64::consts::TAU * (torque + 3e4) / (INDICATED * LHV) * 3_600.0;
    let burnt = 1e5 - w.agents()[0].fuel.value();
    println!("ship: {:.1} rpm, {:.0} kN·m, {burnt:.1} kg an hour", low * 60.0, torque / 1e3);
    assert!((burnt - fuel).abs() <= 1e-6 * fuel, "burnt {burnt} kg, by hand {fuel}");

    let most = 0.5 * torque;
    let mut w = alone(ship(most), flat(50), rho, None);
    let k = w.add(agent(0, (1, 8), 0.0, 7.0, 1e5)).unwrap();
    for now in 1..=7_200 * 240 {
        w.tick(now);
    }
    let v = w.agents()[k].speed.value();
    let mut n = 1.0;
    for _ in 0..60 {
        n *= libm::sqrt(0.98 * most / loads(n, v).1);
    }
    println!("half its torque: {v:.3} m/s at {:.1} rpm", n * 60.0);
    assert!((loads(n, v).0 - resists(v)).abs() < 1e-3 * resists(v), "{} N at {v} m/s", loads(n, v).0);

    // Holed, 200 cm² 4 m under its waterline: `0.6 A √(2 g h)` = 0.1063 m³/s comes in. Pumps that throw out half of
    // that let it go down once 100 m³ are in it; pumps that throw out more keep it dry.
    let breach = Breach { area: SquareMeters::new(0.02), under: Meters::new(4.0) };
    let comes = 0.6 * 0.02 * (2.0 * 9.806_65 * 4.0f64).sqrt();
    for (pumps, sinks) in [(0.5 * comes, Some(200.0 / comes)), (1.1 * comes, None)] {
        let limits =
            Limits { reserve: CubicMeters::new(100.0), pumps: CubicMetersPerSecond::new(pumps), ..Limits::default() };
        let mut w = alone(Archetype { limits, ..ship(1.5e6) }, flat(50), rho, None);
        w.add(StatAgent { breach, ..agent(0, (1, 8), 0.0, 7.0, 1e5) }).unwrap();
        for now in 1..=2_400 * 240 {
            w.tick(now);
        }
        let a = w.agents()[0];
        match sinks {
            Some(by) => {
                assert_eq!((a.stranded, a.speed.value()), (Stranded::Foundered, 0.0));
                assert!((a.hours.value() - by).abs() < 0.2, "it sank after {} s, by hand {by}", a.hours.value());
            }
            None => assert!(a.stranded == Stranded::No && a.flooded.value() == 0.0 && a.speed.value() > 6.9),
        }
    }
}

/// A 1,100 kg aircraft with 60 kg of fuel aboard, 0.5 m² of drag area and `e b²` of 96.8 m², at 55 m/s in air of
/// 1.0 kg/m³. By hand, its drag is `½ ρ v² C_D S + W²/(½ ρ v² π e b²)`, its weight falling as it burns; stepped here a
/// second at a time with its screw's turns found by halving, half an hour's fuel agrees to 1e-4. Flown on until its
/// tank is dry, it waits where it was, to be brought near and flown down.
#[test]
fn an_aircraft_grows_lighter_and_does_not_glide_on_a_line() {
    let (thrust, torque) = ([0.12, -0.04, -0.08], [0.009_5, -0.001, -0.003]);
    let against = Against::Air { span: SquareMeters::new(96.8), slowest: MetersPerSecond::new(32.0) };
    let kind = Archetype {
        drag_area: SquareMeters::new(0.5),
        efficiency: 1.0,
        tank: Some(Kilograms::new(60.0)),
        ..mover(
            1_100.0,
            (55.0, 0.5, 0.3),
            against,
            Drive::Screw(screw(1.9, thrust, torque)),
            engine((60.0, 290.0), 450.0, 20.0),
        )
    };
    let mut w = alone(kind, flat(40), 1.0, None);
    let k = w.add(agent(0, (1, 8), 0.0, 55.0, 60.0)).unwrap();
    for now in 1..=1_800 * 240 {
        w.tick(now);
    }
    let (q, mut mass) = (0.5 * 55.0 * 55.0, 1_100.0);
    for _ in 0..1_800 {
        let weight = mass * G;
        let drag = 0.5 * q + weight * weight / (q * core::f64::consts::PI * 96.8);
        let (mut low, mut high) = (28.0, 60.0);
        for _ in 0..50 {
            let n: f64 = 0.5 * (low + high);
            if n * n * 1.9_f64.powi(4) * parabola(thrust, 55.0 / (1.9 * n)) < drag { low = n } else { high = n }
        }
        let torque = low * low * 1.9_f64.powi(5) * parabola(torque, 55.0 / (1.9 * low));
        mass -= low * core::f64::consts::TAU * (torque + 20.0) / (INDICATED * LHV);
    }
    let burnt = 60.0 - w.agents()[k].fuel.value();
    println!("aircraft: {burnt:.4} kg in half an hour, by hand {:.4}", 1_100.0 - mass);
    assert!((burnt - (1_100.0 - mass)).abs() < 1e-4 * burnt, "burnt {burnt}, by hand {}", 1_100.0 - mass);

    let dry = |w: &StatWorld| w.agents()[k].stranded == Stranded::Aloft;
    let mut now = 1_800 * 240;
    while !dry(&w) && now < 40_000 * 240 {
        now += 1;
        w.tick(now);
    }
    let fell: StatAgent = w.agents()[k];
    for later in 1..=240 {
        w.tick(now + later);
    }
    assert!(dry(&w) && w.agents()[k].at == fell.at && fell.speed.value() > 54.0, "{fell:?}");
    let near = w.bring_near(k, now + 240).unwrap();
    assert_eq!((near.at, near.speed), (fell.at, fell.speed), "brought near where it was");
}
