//! LOD-13: a loaded pickup hauled up a grade, near by all the way and far and back. LV-10: its fuel cut at every tier.

use kn_couple_lod::engine_at;
use kn_lod_systems::{Archetype, Puff, Ring, Rubbed, StatAgent, StatWorld, Stranded};
use kn_math::DVec3;
use kn_physics::Payload;
use kn_units::{
    Amps, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, Radians, RadiansPerSecond,
    Seconds,
};

use super::{Power, run_up};
use crate::lod::car::tests::{SECOND, settled};
use crate::lod::{Car, Hills, Standing, Waves};
use crate::machines::specs::four_five;

/// Its load, kg, and the seconds it hauls it.
const LOAD: f64 = 1_500.0;
const HAUL: usize = 90;

/// A pickup of the statistical world and, while it is near, its own body and engine.
struct Pickup {
    world: StatWorld,
    body: Option<(Car, Option<Power>)>,
}

impl Pickup {
    fn new(kind: &Archetype, road: &Hills, speed: MetersPerSecond) -> Self {
        let mut world = StatWorld::new(
            road.0.clone(),
            vec![kind.clone()],
            KilogramsPerCubicMeter::new(1.225),
            Kelvin::new(288.15).unwrap(),
        );
        let agent = StatAgent {
            id: 0,
            archetype: 0,
            lane: 0,
            at: Meters::new(500.0),
            speed,
            fuel: Kilograms::new(40.0),
            charge: kind.capacity,
            engine: Kelvin::new(345.0).unwrap(),
            odometer: Meters::new(0.0),
            hours: Seconds::new(0.0),
            rubbed: Rubbed::default(),
            puff: Puff::default(),
            wheel: Radians::new(0.0),
            gear: 0,
            breach: kn_lod_systems::Breach::default(),
            flooded: kn_units::CubicMeters::new(0.0),
            stranded: Stranded::No,
            last: 0,
        };
        world.add(agent).unwrap();
        Self { world, body: None }
    }

    /// Set down near by at tick `now`.
    fn come(&mut self, standing: &Standing, road: &Hills, now: u64) {
        let a = self.world.bring_near(0, now).unwrap();
        self.body = Some((standing.at(road, a.at, a.speed).unwrap(), None));
    }

    /// One tick of it as it is.
    fn step(&mut self, road: &Hills, kind: &Archetype, now: u64, whole: bool) {
        self.world.tick(now);
        let Some((car, power)) = &mut self.body else { return };
        let drawn = self.world.drive(0, now).unwrap();
        let (from, v, _) = car.motion();
        car.world.apply_force(car.frame, v.normalize_or(DVec3::X) * -drawn.drag.value(), from.position);
        if whole && power.is_none() {
            let a = &self.world.agents()[0];
            *power = Some(Power::fit(car, kind, run_up(kind, a, &drawn).unwrap(), (a, &drawn)).unwrap());
        } else if !whole && let Some(p) = power.take() {
            let _ = p.take_out(car);
        }
        if let Some(p) = power {
            assert!(car.driven(road, p, kind, &drawn));
            let (fuel, coolant) = p.left();
            self.world.keep(0, fuel, coolant);
        } else {
            assert!(car.step(road, drawn.torque.value() / 4.0));
        }
        let (to, v, _) = car.motion();
        self.world.follow(0, Meters::new(to.position.x - from.position.x), MetersPerSecond::new(v.length()));
    }
}

/// LOD-13: a 2 t pickup with 1.5 t on it hauls up 4 % in one gear for a minute and a half at 21 m/s, behind its engine's
/// own cylinders all the way, and a twin that goes far and comes back: its engine's map in place of its cylinders after
/// 10 s, its suspension's reduced tree after 20 s, a statistical vehicle from 30 s to 60 s, and back the same way, its
/// engine run up and fitted again for the last 10 s. The design's haul is five minutes; both are steady long before the
/// end of this one.
#[test]
fn lod_13_a_pickup_hauls_uphill_far_and_back() {
    let mut car = Car::new(0.0, 4_000.0).unwrap();
    let load = Payload::point(Kilograms::new(LOAD), DVec3::new(-0.6, 0.35, 0.0));
    assert!(car.world.set_body_payload(car.frame, load, DVec3::ZERO));
    for _ in 0..4 * SECOND {
        assert!(car.step(&Waves::default(), 0.0));
    }
    let mut kind = car.archetype().unwrap();
    kind.mass = Kilograms::new(kind.mass.value() + LOAD);
    kind.gears = vec![3.4];
    // Nothing lost or drawn that the car near by has no part for.
    (kind.efficiency, kind.drawn) = (1.0, Amps::new(0.0));
    kind.driver.desired = MetersPerSecond::new(22.0);
    // What its engine gives its coolant, as it runs here.
    let steady = engine_at(
        &four_five(None).unwrap(),
        RadiansPerSecond::new(21.0 * 3.4 / kind.radius.value()),
        NewtonMeters::new(245.0),
        Seconds::new(6.0),
    );
    kind.to_coolant = steady.unwrap().to_coolant;
    let standing = car.standing().unwrap();
    // Four in a hundred up for 8 km, and down again.
    let climb = |k: u32| Meters::new(0.04 * 10.0 * f64::from(k.min(1_600 - k)));
    let road = Hills(Ring::new(Meters::new(10.0), &(0..1_600).map(climb).collect::<Vec<_>>()).unwrap());

    let speed = MetersPerSecond::new(21.0);
    let (mut near, mut far) = (Pickup::new(&kind, &road, speed), Pickup::new(&kind, &road, speed));
    for p in [&mut near, &mut far] {
        p.come(&standing, &road, 0);
    }
    let (mut now, mut back) = (0, None);
    let (mut jolt, mut slowest) = (0.0_f64, f64::INFINITY);
    for step in 0..HAUL * SECOND {
        now += 1;
        let (s, first) = (step / SECOND, step % SECOND == 0);
        near.step(&road, &kind, now, true);
        match s {
            20 if first => {
                far.body.as_mut().unwrap().0.reduce().unwrap();
            }
            30 if first => {
                far.body = None;
                far.world.send_far(0);
            }
            60 if first => {
                far.come(&standing, &road, now - 1);
                far.body.as_mut().unwrap().0.reduce().unwrap();
            }
            70 if first => {
                far.body.as_mut().unwrap().0.restore().unwrap();
            }
            80 if first => back = Some(far.world.agents()[0].speed.value()),
            _ => {}
        }
        far.step(&road, &kind, now, !(10..80).contains(&s));
        if let Some(was) = back {
            let (car, power) = far.body.as_ref().unwrap();
            jolt = jolt.max((far.world.agents()[0].speed.value() - was).abs());
            slowest = slowest.min(power.as_ref().unwrap().running(car).0);
        }
    }
    let (a, b) = (near.world.agents()[0], far.world.agents()[0]);
    let burnt = [a, b].map(|p| 40.0 - p.fuel.value());
    assert!((burnt[1] / burnt[0] - 1.0).abs() < 0.015, "burnt {burnt:?} kg");
    assert!((a.engine.value() - b.engine.value()).abs() < 2.0, "coolant at {:?} and {:?}", a.engine, b.engine);
    assert!((b.odometer.value() / a.odometer.value() - 1.0).abs() < 5e-3);
    assert!(jolt < 0.1 && slowest > 150.0, "its speed moved {jolt} m/s, its crank fell to {slowest} rad/s");
}

/// The unladen car from 9 m/s on the level to its driver's 20 m/s and over a rise of 5 %, behind its engine, clutch and
/// box, and a twin behind its engine's map: it changes up and down through its gears, its crank neither stalls nor
/// overspeeds, turns with the wheels at its gear's ratio whenever the clutch is in, and the two keep together.
#[test]
fn a_car_changes_gear_through_its_clutch_and_box() {
    let car = settled(4_000.0);
    let mut kind = car.archetype().unwrap();
    kind.driver.desired = MetersPerSecond::new(20.0);
    let standing = car.standing().unwrap();
    let climb = |k: u32| Meters::new(0.5 * f64::from(k.clamp(65, 85) - 65) - 0.5 * f64::from(k.clamp(300, 320) - 300));
    let road = Hills(Ring::new(Meters::new(10.0), &(0..400).map(climb).collect::<Vec<_>>()).unwrap());
    let speed = MetersPerSecond::new(9.0);
    let (mut near, mut far) = (Pickup::new(&kind, &road, speed), Pickup::new(&kind, &road, speed));
    for p in [&mut near, &mut far] {
        p.come(&standing, &road, 0);
    }
    let (mut changes, mut was) = (Vec::new(), None);
    let (mut least, mut most) = (f64::INFINITY, 0.0_f64);
    // What its crank and its wheels have turned in the gear it holds since the last look, and over how many steps.
    let mut turned = (0.0, 0.0, 0);
    for step in 0..32 * SECOND {
        let now = u64::try_from(step + 1).unwrap();
        near.step(&road, &kind, now, true);
        far.step(&road, &kind, now, false);
        let (car, power) = near.body.as_ref().unwrap();
        let power = power.as_ref().unwrap();
        let ((gear, held), crank) = (power.gear(), power.running(car).0);
        if was != Some(gear) {
            changes.push((step, gear));
            was = Some(gear);
        }
        (least, most) = (least.min(crank), most.max(crank));
        let v = near.world.agents()[0].speed.value();
        if step % 240 == 0 {
            let (a, b) = (near.world.agents()[0], far.world.agents()[0]);
            println!(
                "{} s: {:.2} m/s at {:.0} m in {gear}, {:.2} at {:.0} in {}",
                step / 240,
                v,
                a.at.value(),
                b.speed.value(),
                b.at.value(),
                b.gear
            );
        }
        let turns = v * kind.gears[gear] / kind.radius.value();
        turned = if held { (turned.0 + crank, turned.1 + turns, turned.2 + 1) } else { (0.0, 0.0, 0) };
        if turned.2 == 120 {
            // Over half a second, as the crank swings between its firings, by 5 % at 850 rpm.
            println!("in gear {gear} at {v:.2} m/s its crank turns {:.4} of its wheels", turned.0 / turned.1);
            assert!((turned.0 / turned.1 - 1.0).abs() < 0.03, "in gear {gear} at {v} m/s: {turned:?}");
            turned = (0.0, 0.0, 0);
        }
    }
    let gears: Vec<usize> = changes.iter().map(|c| c.1).collect();
    assert!(gears.windows(2).any(|g| g[1] < g[0]) && *gears.iter().max().unwrap() == 5, "{changes:?}");
    assert!(least > 60.0 && most < 251.0, "its crank turned between {least} and {most} rad/s");
    let (a, b) = (near.world.agents()[0], far.world.agents()[0]);
    assert!((a.speed.value() - b.speed.value()).abs() < 1.5, "{} m/s against {}", a.speed, b.speed);
    assert!((a.at.value() - 500.0) / (b.at.value() - 500.0) > 0.9, "{} m against {}", a.at, b.at);
}

/// LV-10: a car's fuel cut at every tier, at 20 m/s on the level. Behind its own cylinders (LOD0), behind their map
/// (LOD1), as its reduced tree (LOD2) and as a statistical vehicle (LOD3) it pulls no more from that moment, its crank's
/// cylinders run down, it stands within a second of its LOD0 twin, and nothing moves it again. Its battery stops none of
/// them: its engine is a diesel on a mechanical pump, which runs on without one.
#[test]
fn lv_10_a_car_whose_fuel_is_cut_stops_at_every_tier() {
    let car = settled(4_000.0);
    let mut kind = car.archetype().unwrap();
    kind.driver.desired = MetersPerSecond::new(20.0);
    let standing = car.standing().unwrap();
    let road = Hills(Ring::new(Meters::new(10.0), &[Meters::new(0.0); 400]).unwrap());
    let stood = [0, 1, 2, 3].map(|tier| {
        let mut p = Pickup::new(&kind, &road, MetersPerSecond::new(20.0));
        if tier < 3 {
            p.come(&standing, &road, 0);
        }
        if tier == 2 {
            p.body.as_mut().unwrap().0.reduce().unwrap();
        }
        let mut now = 0;
        let mut run = |p: &mut Pickup, seconds: usize, stands: bool| {
            for _ in 0..seconds * SECOND {
                now += 1;
                p.step(&road, &kind, now, tier == 0);
                if stands && p.world.agents()[0].speed.value() < 0.01 {
                    break;
                }
            }
            now
        };
        let cut = run(&mut p, 3, false);
        assert!(p.world.agents()[0].speed.value() > 19.0, "LOD{tier} slowed before its fuel was cut");
        let agent = StatAgent { fuel: Kilograms::new(0.0), ..p.world.agents()[0] };
        assert!(p.world.restore(&[(agent, tier < 3)]));
        if let Some((_, Some(power))) = &mut p.body {
            power.fuel = (0.0, power.run.engine.books.fuel);
        }
        let seconds = Seconds::new(f64::from(u32::try_from(run(&mut p, 30, true) - cut).unwrap()) / 240.0);
        let (at, hours) = (p.world.agents()[0].at.value(), p.world.agents()[0].hours);
        run(&mut p, 2, false);
        let a = p.world.agents()[0];
        println!("LOD{tier}: stood after {seconds} and {:.1} m", at - 560.0);
        assert!(a.speed.value() < 0.01 && (a.at.value() - at).abs() < 0.01, "LOD{tier} moved again");
        assert_eq!((a.fuel.value(), a.hours), (0.0, hours), "LOD{tier}: its engine ran on");
        if let Some((car, Some(power))) = &p.body {
            let (crank, pulls) = power.running(car);
            assert!(crank.abs() < 1.0 && pulls < 1.0, "its crank still turns at {crank} rad/s, giving {pulls} N·m");
        }
        seconds.value()
    });
    for (tier, t) in stood.iter().enumerate() {
        assert!((t - stood[0]).abs() < 1.0, "LOD{tier} stood after {t} s, LOD0 after {}", stood[0]);
    }
}

/// The car stops on a hill of 5 % and pulls away again, behind its own engine and behind its map: standing, its driver
/// keeps the brakes on and the clutch down, so it stays where it stopped with its engine idling, and then it pulls away
/// without stalling.
#[test]
fn a_car_stands_on_a_hill_and_pulls_away() {
    let car = settled(4_000.0);
    let mut kind = car.archetype().unwrap();
    let standing = car.standing().unwrap();
    let climb = |k: u32| Meters::new(0.5 * f64::from(k.min(400 - k)));
    let road = Hills(Ring::new(Meters::new(10.0), &(0..400).map(climb).collect::<Vec<_>>()).unwrap());
    for whole in [true, false] {
        let mut p = Pickup::new(&kind, &road, MetersPerSecond::new(10.0));
        p.come(&standing, &road, 0);
        let mut now = 0;
        let (mut stood, mut slowest) = (None, f64::INFINITY);
        for s in 0..24 * SECOND {
            now += 1;
            // Its driver wants to stand from 2 s to 14 s, and then to go.
            let wants = if (2 * SECOND..14 * SECOND).contains(&s) { 1e-9 } else { 12.0 };
            kind.driver.desired = MetersPerSecond::new(wants);
            let kept = p.world.kept();
            p.world = Pickup::new(&kind, &road, MetersPerSecond::new(0.0)).world;
            assert!(p.world.restore(&kept));
            p.step(&road, &kind, now, whole);
            let a = p.world.agents()[0];
            if s == 11 * SECOND {
                stood = Some(a.at.value());
            }
            if s == 14 * SECOND {
                let moved = a.at.value() - stood.unwrap();
                assert!(moved.abs() < 0.01 && a.speed.value() < 0.01, "it moved {moved} m standing");
            }
            if let Some((car, Some(power))) = &p.body {
                slowest = slowest.min(power.running(car).0);
            }
        }
        let v = p.world.agents()[0].speed.value();
        println!("whole {whole}: {v:.2} m/s ten seconds after it pulls away, crank at least {slowest:.1} rad/s");
        assert!(v > 6.0 && slowest > 30.0, "{v} m/s, its crank down to {slowest} rad/s");
    }
}
