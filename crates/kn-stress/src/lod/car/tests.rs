//! LOD-02 and LOD-03: a double-wishbone car driven whole and as its reduced tree.

use kn_math::DVec3;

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
    println!("{runs:?}");
    let [(whole, swung, _), (back, swings, pop)] = &runs;
    let far = whole.0.position.x;
    assert!((back.0.position.x - far).abs() < 5e-3 * far, "{} m against {far}", back.0.position.x);
    assert!((back.1.x / whole.1.x - 1.0).abs() < 5e-3, "{} m/s against {}", back.1.x, whole.1.x);
    assert!(*pop < 2e-3, "jumps {pop} m");
    for (a, b) in swung.iter().zip(swings) {
        assert!((0.7..1.05).contains(&(b / a)), "{b} against {a}");
    }
}
