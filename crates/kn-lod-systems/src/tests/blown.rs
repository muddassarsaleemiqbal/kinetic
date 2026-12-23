//! The wind on the statistical tier's routes and the current in them (`lod-systems.md` §3.1), and a hull's own table (§2.2).

use super::ways::engine;
use super::ways::{alone, mover, screw, train};
use super::{AIR, agent, flat};
use crate::{
    AeroPolar, Against, Archetype, Blows, Breach, Built, Drive, HullDrag, HullSlice, HullTable, StatAgent, StatWorld,
    Stranded,
};
use kn_math::DVec3;
use kn_units::{CubicMeters, Kilograms, Meters, MetersPerSecond, Newtons, SquareMeters};

/// The way round a ring of `km` with this wind and current all along it, m/s with a vehicle and across it.
fn all_along(km: u32, wind: [f64; 2], current: [f64; 2]) -> Vec<Blows> {
    let of = |pair: [f64; 2]| pair.map(MetersPerSecond::new);
    vec![Blows { along: 0.0..1e3 * f64::from(km), wind: of(wind), current: of(current) }]
}

/// What the second archetype's one vehicle burns in ten minutes after ten to settle, kg, and how fast it goes over the ground, m/s.
fn settles(mut w: StatWorld, blows: Vec<Blows>, speed: f64) -> (f64, f64) {
    w.blow(8, blows);
    let k = w.add(agent(0, (1, 8), 0.0, speed, 5e4)).unwrap();
    (1..=600 * 240).for_each(|now| w.tick(now));
    let before = w.agents()[k];
    (600 * 240 + 1..=1_200 * 240).for_each(|now| w.tick(now));
    let after = w.agents()[k];
    (before.fuel.value() - after.fuel.value(), (after.odometer.value() - before.odometer.value()) / 600.0)
}

/// The train at 20 m/s, whose drag is `½ ρ C_D A |u| u_x` in the air `u` that meets it: into 10 m/s it is `30² / 20²` of its calm one, with 10 m/s behind it `10² / 20²`, and 15 m/s across it makes
/// it `√(20² + 15²) / 20` of it, 25 %. What it burns follows its shaft's power, which is its force's, over what its engine turns against. A polar that says the same gives the same.
#[test]
fn a_train_burns_more_into_the_wind() {
    let rolls = 5e6 * super::G * (0.000_664 + 1.118e-5 * 20.0);
    let calm = 0.5 * AIR * 254.0 * 400.0;
    let polar = |yaw: usize| {
        let (s, c) = (core::f64::consts::TAU * f64::from(u32::try_from(yaw).unwrap()) / 720.0).sin_cos();
        [DVec3::new(-254.0 * c, 0.0, -254.0 * s), DVec3::ZERO]
    };
    let shape = AeroPolar::new(720, &[0.0], (0..720).map(polar).collect());
    let mut burnt = Vec::new();
    for (wind, share) in [([0.0, 0.0], 1.0), ([-10.0, 0.0], 2.25), ([10.0, 0.0], 0.25), ([0.0, 15.0], 1.25)] {
        for built in [Built::default(), Built { shape: shape.clone(), hull: None }] {
            // A motor drive in one notch: what its engine turns against is the same in every wind.
            let mut kind = Archetype { built, ..train() };
            if let Drive::Motors { notches, .. } = &mut kind.drive {
                *notches = vec![kn_units::RadiansPerSecond::new(110.0)];
            }
            let (fuel, speed) = settles(alone(kind, flat(20), AIR, None), all_along(20, wind, [0.0; 2]), 20.0);
            let torque = (rolls + share * calm) * 20.0 / 0.85 / 110.0;
            let hand = 110.0 * (torque + 2e3) / (super::INDICATED * super::LHV) * 600.0;
            println!("{wind:?}: {fuel:.2} kg at {speed:.3} m/s, by hand {hand:.2}");
            assert!((fuel / hand - 1.0).abs() < 1e-4 && (speed - 20.0).abs() < 1e-3, "{wind:?}: {fuel} of {hand}");
            burnt.push(fuel);
        }
    }
}

/// An aircraft whose pilot holds 55 m/s through the air burns the same an hour in any wind, and makes `55 + 10` m/s over the ground with one behind it, `55 − 10` into it, and `√(55² − 20²)` =
/// 51.2 with 20 m/s across it, its nose turned into it. A ship the same in its water: 1.5 m/s of current with it, against it and across it.
#[test]
fn what_carries_it_carries_it() {
    let wings = Against::Air { span: SquareMeters::new(96.8), slowest: MetersPerSecond::new(32.0) };
    let propeller = screw(1.9, [0.12, -0.04, -0.08], [0.009_5, -0.001, -0.003]);
    let map = engine((60.0, 290.0), 450.0, 20.0);
    let aircraft = Archetype {
        drag_area: SquareMeters::new(0.5),
        efficiency: 1.0,
        ..mover(1_100.0, (55.0, 0.5, 0.3), wings, Drive::Screw(propeller), map)
    };
    let steps: Vec<_> = (0..=10).map(|k| Newtons::new(8_163.0 * f64::from(k * k))).collect();
    let hull = HullDrag::new(MetersPerSecond::new(1.0), &steps).unwrap();
    let water = Against::Water { hull, carried: Kilograms::new(1e6) };
    let behind = screw(6.0, [0.35, -0.25, -0.15], [0.045, -0.02, -0.02]);
    let ship = Archetype {
        length: Meters::new(150.0),
        ..mover(2e7, (7.0, 0.02, 0.02), water, Drive::Screw(behind), engine((3.0, 14.0), 1.5e6, 3e4))
    };
    for (kind, rho, own, w) in [(aircraft, 1.0, 55.0, [10.0, 20.0]), (ship, 1_025.0, 7.0, [1.5, 1.5])] {
        let goes = |with: f64, across: f64| {
            let moves = [with, across];
            let blows = if rho > 10.0 { all_along(50, [0.0; 2], moves) } else { all_along(50, moves, [0.0; 2]) };
            let over = (own * own - across * across).sqrt() + with;
            let (fuel, speed) = settles(alone(kind.clone(), flat(50), rho, None), blows, over);
            println!("{with} {across}: {fuel:.4} kg, {speed:.4} m/s of {over:.4}");
            assert!((speed - over).abs() < 1e-3 * over, "{moves:?}: {speed} m/s of {over}");
            fuel
        };
        let calm = goes(0.0, 0.0);
        for (with, across) in [(w[0], 0.0), (-w[0], 0.0), (0.0, w[1])] {
            let fuel = goes(with, across);
            assert!((fuel / calm - 1.0).abs() < 1e-3, "{with} {across}: {fuel} kg of {calm}");
        }
    }
}

/// A box of 100 × 20 × 10 m and 10,000 t, its centre of mass 6 m up, floats in water of 1,000 kg/m³ at 5 m with `KB + B² / 12 T − KG` = 2.5 + 6.67 − 6 = 3.17 m of height left. Holed, what comes in puts it
/// deeper: 5,000 t at 7.5 m, and it goes down as the water over its deck would, at 10,000 t. One whose centre of mass is at 8.5 m turns over first, where `T / 2 + 33.3 / T` comes down to that, at 6.14 m and 2,275 t.
#[test]
fn a_holed_ship_settles_by_its_own_hull_until_it_goes() {
    let slices: Vec<_> = (0..=10u32)
        .map(|k| HullSlice {
            volume: CubicMeters::new(2_000.0 * f64::from(k)),
            waterplane: SquareMeters::new(2_000.0),
            buoyancy: Meters::new(0.5 * f64::from(k)),
            transverse: 100.0 * 8_000.0 / 12.0,
            longitudinal: 20.0 * 1e6 / 12.0,
        })
        .collect();
    let table = HullTable::new(Meters::new(1.0), slices).unwrap();
    let steps = [0.0, 1e4, 4e4].map(Newtons::new);
    let turns = 8.5 - (8.5_f64 * 8.5 - 4.0 * 0.5 * 400.0 / 12.0).sqrt();
    for (centre, by) in [(6.0, 1e4), (8.5, 2_000.0 * turns - 1e4)] {
        let hull = HullDrag::new(MetersPerSecond::new(1.0), &steps).unwrap();
        let against = Against::Water { hull, carried: Kilograms::new(0.0) };
        let kind = Archetype {
            built: Built { shape: None, hull: Some((table.clone(), Meters::new(centre))) },
            ..mover(
                1e7,
                (2.0, 0.02, 0.02),
                against,
                Drive::Screw(screw(6.0, [0.35, -0.25, -0.15], [0.045, -0.02, -0.02])),
                engine((3.0, 14.0), 1.5e6, 3e4),
            )
        };
        let mut w = alone(kind, flat(50), 1_000.0, None);
        let breach = Breach { area: SquareMeters::new(1.0), under: Meters::new(4.0) };
        let k = w.add(StatAgent { breach, ..agent(0, (1, 8), 0.0, 2.0, 1e5) }).unwrap();
        let first = w.afloat(k).unwrap();
        assert!((first.draft.value() - 5.0).abs() < 1e-6, "{first:?}");
        let height = 2.5 + 400.0 / 60.0 - centre;
        assert!((first.gm.0.value() - height).abs() < 1e-6, "{first:?}, by hand {height}");
        let mut now = 0;
        while w.agents()[k].stranded == Stranded::No && now < 3_600 * 240 {
            now += 1;
            w.tick(now);
        }
        // Its table is in the volume of the lane's water; what comes in is the sea's 1,025 kg/m³.
        let took = 1.025 * w.agents()[k].flooded.value();
        println!(
            "centre at {centre} m: {:?} with {took:.0} t in it after {:.0} s, by hand {by:.0}",
            w.agents()[k].stranded,
            w.agents()[k].hours.value()
        );
        assert!(w.agents()[k].stranded == Stranded::Foundered && (took / by - 1.0).abs() < 0.02, "{took} t of {by}");
        assert!(w.afloat(k).is_none(), "gone down");
    }
}
