//! LOD-02 and LOD-03: a double-wishbone car driven whole and as its reduced tree.

use kn_lod_mech::{Pace, guards_meet};
use kn_math::DVec3;
use kn_physics::{Payload, Pose};
use kn_units::{Kilograms, Seconds};

use super::{Car, Waves};
use crate::DT_COUPLED;

/// Steps in a second.
pub const SECOND: usize = 240;

/// The car settled on a flat road, its dampers at `damping`.
pub fn settled(damping: f64) -> Car {
    let mut car = Car::new(0.0, damping).unwrap();
    for _ in 0..4 * SECOND {
        assert!(car.step(&Waves::default(), 0.0));
    }
    car
}

/// How fast the car swings after a push of `force` N up at `arm` m ahead of its centre and down (or up) as far behind
/// it, over a tenth of a second, Hz: from the times `read` crosses where it came to rest.
fn swings(car: &mut Car, (arm, behind): (f64, f64), read: impl Fn(&Car) -> f64) -> f64 {
    let rest = read(car);
    for _ in 0..SECOND / 10 {
        for (x, share) in [(arm, 1.0), (-arm, behind)] {
            let at = car.motion().0.transform_point(DVec3::X * x);
            car.world.apply_force(car.frame, DVec3::Y * 1_000.0 * share, at);
        }
        assert!(car.step(&Waves::default(), 0.0));
    }
    let (mut last, mut crossed) = (read(car) - rest, Vec::new());
    for k in 0..4 * SECOND {
        assert!(car.step(&Waves::default(), 0.0));
        let now = read(car) - rest;
        if (now < 0.0) != (last < 0.0) {
            crossed.push((f64::from(u32::try_from(k).unwrap()) + last / (last - now)) * DT_COUPLED);
        }
        last = now;
    }
    let turns = f64::from(u32::try_from(crossed.len() - 1).unwrap()) / 2.0;
    turns / (crossed.last().unwrap() - crossed[0])
}

/// The car from 6 s on, its suspension swapped for the reduced one where `reduced`, both given 2 s to settle again.
fn at_rest(reduced: bool) -> Car {
    let mut car = settled(400.0);
    if reduced {
        car.reduce().unwrap();
    }
    for _ in 0..2 * SECOND {
        assert!(car.step(&Waves::default(), 0.0));
    }
    car
}

#[test]
fn lod_02_a_reduced_car_stands_and_swings_as_the_whole_one() {
    let mut car = settled(4_000.0);
    let stood = car.motion().0.position.y;
    car.reduce().unwrap();
    assert_eq!(car.world.moving_parts(), (9, 8), "a frame, four carriers and four wheels");
    for _ in 0..3 * SECOND {
        assert!(car.step(&Waves::default(), 0.0));
    }
    let off = car.motion().0.position.y - stood;
    println!("rides {:.2} mm off", off * 1e3);
    assert!(off.abs() < 1e-3, "rides {off} m off");

    let height = |c: &Car| c.motion().0.position.y;
    let pitch = |c: &Car| (c.motion().0.rotation * DVec3::X).y;
    let [whole, reduced] = [false, true]
        .map(|r| [swings(&mut at_rest(r), (1.5, 1.0), height), swings(&mut at_rest(r), (1.5, -1.0), pitch)]);
    println!("bounce and pitch, Hz: whole {whole:.4?}, reduced {reduced:.4?}");
    for (a, b) in whole.iter().zip(reduced) {
        assert!((b / a - 1.0).abs() < 0.015, "{b} against {a} Hz");
    }
}

/// A 5 cm bump 2 m long taken at 10 m/s, whole and reduced from before it to after it.
#[test]
fn lod_02_a_reduced_car_takes_a_bump_as_the_whole_one() {
    let road = Waves { waves: Vec::new(), bump: Some([14.0, 0.05, 2.0]) };
    let runs = [false, true].map(|reduced| {
        let mut car = Car::new(10.0, 4_000.0).unwrap();
        let (mut top, mut lost) = (0.0_f64, 0.0);
        let mut stood = 0.0;
        for k in 0..4 * SECOND {
            if k == SECOND {
                stood = car.motion().0.position.y;
                if reduced {
                    lost += car.reduce().unwrap().value();
                }
            }
            if reduced && k == 3 * SECOND {
                lost += car.restore().unwrap().value();
            }
            assert!(car.step(&road, 0.0), "at step {k}");
            if k > SECOND {
                top = top.max(car.motion().0.position.y - stood);
            }
        }
        (top, lost, car.world.kinetic_energy().value(), car.motion().0.position.x)
    });
    println!("{runs:.4?}");
    let [(a, _, energy, far), (b, lost, left, came)] = runs;
    assert!((b / a - 1.0).abs() < 0.05, "lifts {b} m against {a}");
    assert!(lost.abs() < 1e-3 * energy, "{lost} J of {energy}");
    assert!((left / energy - 1.0).abs() < 2e-3, "{left} J against {energy}");
    assert!((came / far - 1.0).abs() < 5e-3, "at {came} m against {far}");
}

/// A steered car at 10 m/s turned left by a third of its rack's stroke, then right: whole, and reduced from 1 s to 5 s.
/// The reduced one goes round as the whole one does, and its linkage goes back in place with its wheels turned.
#[test]
fn lod_02_a_reduced_car_steers_as_the_whole_one() {
    let runs = [false, true].map(|reduced| {
        let mut car = Car::steered(10.0, 4_000.0).unwrap();
        let mut turned = Vec::new();
        for k in 0..6 * SECOND {
            if reduced && k == SECOND {
                car.reduce().unwrap();
            }
            if reduced && k == 5 * SECOND {
                car.restore().unwrap();
            }
            let t = f64::from(u32::try_from(k).unwrap()) / 240.0;
            car.steer(if t < 3.0 { 0.3 * (t - 1.0).clamp(0.0, 1.0) } else { 0.3 - 0.6 * (t - 3.0).min(1.0) });
            assert!(car.step(&Waves::default(), 0.0), "at step {k}");
            if k % SECOND == SECOND - 1 {
                let (pose, v, w) = car.motion();
                turned.push([pose.position.x, pose.position.z, w.y, v.length()]);
            }
        }
        turned
    });
    println!("{runs:.3?}");
    let [whole, reduced] = &runs;
    assert!(whole[2][2].abs() > 0.2, "turns at {} rad/s", whole[2][2]);
    for (a, b) in whole.iter().zip(reduced) {
        assert!((a[2] - b[2]).abs() < 0.02 * whole[2][2].abs(), "turns at {} rad/s against {}", b[2], a[2]);
        assert!((a[0] - b[0]).hypot(a[1] - b[1]) < 0.3, "at {b:?} against {a:?}");
    }
}

/// Two cars at 20 m/s on a wavy road for a minute, one reduced from 20 s to 40 s.
#[test]
fn lod_03_a_car_goes_far_and_comes_back() {
    let road = Waves { waves: vec![[0.03, 31.0], [0.012, 11.0], [0.005, 5.3]], bump: None };
    let hold = |car: &Car| (2_000.0 * (20.0 - car.motion().1.x)).clamp(-800.0, 800.0);
    let runs = [false, true].map(|reduced| {
        let mut car = Car::new(20.0, 4_000.0).unwrap();
        let (mut swung, mut pop) = ([0.0; 2], 0.0_f64);
        for k in 0..60 * SECOND {
            if reduced && (k == 20 * SECOND || k == 40 * SECOND) {
                let (energy, stood) = (car.world.kinetic_energy().value(), car.motion().0.position);
                let lost = if k == 20 * SECOND { car.reduce() } else { car.restore() }.unwrap().value();
                println!("{lost:.3} J of {energy:.0}");
                assert!(lost.abs() < 1e-3 * energy, "{lost} J of {energy}");
                pop = pop.max(car.motion().0.position.distance(stood));
            }
            let torque = hold(&car);
            assert!(car.step(&road, torque), "at step {k}");
            if (22 * SECOND..38 * SECOND).contains(&k) {
                let (_, v, w) = car.motion();
                swung[0] += v.y * v.y;
                swung[1] += w.z * w.z;
            }
        }
        (car.motion(), swung.map(f64::sqrt), pop)
    });
    let [(whole, swung, _), (back, swings, pop)] = &runs;
    let far = whole.0.position.x;
    assert!((back.0.position.x - far).abs() < 5e-3 * far, "{} m against {far}", back.0.position.x);
    assert!((back.1.x / whole.1.x - 1.0).abs() < 5e-3, "{} m/s against {}", back.1.x, whole.1.x);
    assert!(*pop < 2e-3, "jumps {pop} m");
    for (a, b) in swung.iter().zip(swings) {
        assert!((0.7..1.05).contains(&(b / a)), "{b} against {a}");
    }
}

/// LOD-02's car over the same 20 m/s road for twenty seconds, whole at 240 Hz, whole at 60 Hz as LOD1 is stepped and
/// reduced at 30 Hz as LOD2 is: it goes as far, stands as high on average within 2 mm and heaves and pitches as much
/// within 15 %.
#[test]
fn a_car_rides_the_same_at_every_tiers_own_rate() {
    let road = Waves { waves: vec![[0.03, 31.0], [0.012, 11.0], [0.005, 5.3]], bump: None };
    let hold = |car: &Car| (2_000.0 * (20.0 - car.motion().1.x)).clamp(-800.0, 800.0);
    let runs = [(false, 1), (false, 4), (true, 8)].map(|(reduced, every)| {
        let mut car = Car::new(20.0, 4_000.0).unwrap();
        for _ in 0..2 * SECOND {
            let torque = hold(&car);
            assert!(car.step(&road, torque));
        }
        if reduced {
            car.reduce().unwrap();
        }
        let ticks = f64::from(u32::try_from(every).unwrap());
        assert!(car.world.set_step(Seconds::new(ticks * DT_COUPLED)));
        let (mut swung, steps) = ([0.0; 3], 20 * SECOND / every);
        for _ in 0..steps {
            let torque = hold(&car);
            assert!(car.step(&road, torque));
            let (at, v, w) = car.motion();
            swung = [swung[0] + at.position.y, swung[1] + v.y * v.y, swung[2] + w.z * w.z];
        }
        let [stood, heave, pitch] = swung.map(|x| x / f64::from(u32::try_from(steps).unwrap()));
        (car.motion().0.position.x, stood, heave.sqrt(), pitch.sqrt())
    });
    let near = runs[0];
    for far in &runs[1..] {
        assert!((far.0 / near.0 - 1.0).abs() < 1e-3 && (far.1 - near.1).abs() < 2e-3, "{runs:?}");
        assert!((far.2 / near.2 - 1.0).abs() < 0.15 && (far.3 / near.3 - 1.0).abs() < 0.15, "{runs:?}");
    }
}

/// LOD-04: a car with 3 t on it at 25 m/s runs into the back of one at 15 m/s that is stepped, reduced, at 30 Hz: their
/// guards meet, the slow one is brought up to the clock, whole and into the fast one's world before they touch, and
/// blow falls on the same step and leaves both going, half a second on, as where both were whole at 240 Hz throughout,
/// within 0.1 % (1 % asked).
#[test]
fn lod_04_a_far_car_is_run_into_by_a_near_one() {
    let road = Waves::default();
    let runs = [false, true].map(|far| {
        let (mut fast, mut slow) = (Car::new(25.0, 4_000.0).unwrap(), Car::new(15.0, 4_000.0).unwrap());
        let load = Payload::point(Kilograms::new(3_000.0), DVec3::ZERO);
        assert!(fast.world.set_body_payload(fast.frame, load, DVec3::X * 25.0));
        // Out of the fast one's group, and thirty metres on.
        for b in slow.world.bodies().collect::<Vec<_>>() {
            slow.world.set_group(b, 2);
        }
        let ahead = slow.motion().0.position + DVec3::X * 30.0;
        let turning: Vec<_> =
            slow.vehicle.wheels.iter().map(|w| (w.hub, DVec3::NEG_Z * 15.0 / w.radius.value())).collect();
        let pose = Pose::new(ahead, slow.motion().0.rotation);
        slow.world.launch(slow.frame, pose, (DVec3::X * 15.0, DVec3::ZERO), &turning).unwrap();
        let mut pace = Pace::new(5, 0);
        if far {
            slow.reduce().unwrap();
            pace.every(8);
        }
        let mut now = 0;
        while !guards_meet(&fast.world, &slow.world) {
            now += 1;
            assert!(now < 5 * 240, "they never met");
            assert!(fast.step(&road, 0.0));
            if let Some(h) = pace.due(now) {
                slow.world.set_step(h);
                assert!(slow.step(&road, 0.0));
            }
        }
        if let Some(h) = pace.catch_up(now) {
            slow.world.set_step(h);
            assert!(slow.step(&road, 0.0));
        }
        if far {
            slow.restore().unwrap();
        }
        for car in [&mut fast, &mut slow] {
            car.world.set_step(Seconds::new(DT_COUPLED));
            car.world.recount(now);
        }
        let apart = slow.motion().0.position.x - fast.motion().0.position.x;
        assert!(apart > 6.0, "joined {apart} m apart");
        let ids = fast.world.absorb(&slow.world).unwrap();
        slow.tyres.iter_mut().for_each(|t| t.renumber(&ids));
        fast.tyres.append(&mut slow.tyres);
        let struck = ids.body(slow.frame);
        let speeds = |car: &Car| [car.frame, struck].map(|b| car.world.velocity(b).unwrap().0.x);
        let mut blow = None;
        for k in 0..2 * SECOND {
            assert!(fast.step(&road, 0.0));
            if blow.is_none() && speeds(&fast)[1] > 15.5 {
                blow = Some(k);
            }
            if blow.is_some_and(|b| k == b + SECOND / 2) {
                break;
            }
        }
        (now + u64::try_from(blow.unwrap()).unwrap(), speeds(&fast))
    });
    assert!(runs[0].0 == runs[1].0 && runs[0].1.iter().all(|v| (21.0..22.5).contains(v)), "{runs:?}");
    for (a, b) in runs[0].1.iter().zip(runs[1].1) {
        assert!((b / a - 1.0).abs() < 1e-3, "{runs:?}");
    }
}
