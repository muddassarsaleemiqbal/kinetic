//! MECH-08 (`validation.md` §2.6): a pickup's pull away to 100 km/h and its stop from there, against the same road loads
//! integrated by hand (Gillespie, *Fundamentals of Vehicle Dynamics*, §§2.2, 2.3 and 3.2); and how fast a car goes flat out.

use kn_couple_traction::Plane;
use kn_units::{NewtonMeters, Radians};

use super::super::build::Car;
use super::super::design::{Design, Spring, Steers};
use super::super::driver::Channel;
use super::{Cars, Kind, RATE, Test};

const G: f64 = 9.81;
const DT: f64 = 1.0 / 240.0;
/// 100 km/h.
const FAST: f64 = 100.0 / 3.6;

/// The case's pickup: 2,200 kg, `C_d A` 1.25 m², 135 kW at its four wheels. Its wheels are 55 kg each with what turns with
/// them, which the case's factor of 1.08 on its mass stands for.
const PICKUP: Design = Design {
    mass: 2_200.0,
    wheelbase: 3.3,
    track: 1.65,
    height: 0.70,
    front: 0.55,
    size: [5.4, 1.1, 1.9],
    tyres: ["255/70R17 112H", "255/70R17 112H"],
    corner: [30.0, 55.0],
    springs: [Spring::Coil([0.015, 0.115, 7.9]), Spring::Coil([0.014, 0.115, 7.0])],
    dampers: [[0.046, 4.0e5, 1.8e5], [0.040, 4.0e5, 1.8e5]],
    bars: [0.019, 0.013],
    steering: Steers {
        rack: [0.05, 0.075],
        arm: 0.14,
        trail: 0.03,
        rods: 610e3,
        shank: 0.014,
        friction: 200.0,
        oil: false,
        most: 12e3,
    },
    brakes: 0.68,
    filling: 0.0,
    driven: [0.5, 0.5],
    power: 135e3,
    drag: 1.25,
    made_for: None,
    live: false,
    cab: None,
    run_flat: false,
    arms: false,
};
/// What its tyres' rolling, `C_rr`, and its turning wheels take in the case.
const ROLLING: f64 = 0.012;
const TURNING: f64 = 1.08;

/// It on dry asphalt at `speed`, settled for two seconds.
fn pickup(speed: f64) -> Car {
    let mut car = Car::new(PICKUP, (kn_math::DQuat::IDENTITY, None), speed).unwrap();
    for _ in 0..2 * RATE {
        let off = speed - forward(&car);
        car.drive(2.0 * PICKUP.mass * off * radius(&car));
        assert!(step(&mut car));
    }
    car
}
fn step(car: &mut Car) -> bool {
    car.step(|_| Plane::slope(Radians::new(0.0)))
}
fn forward(car: &Car) -> f64 {
    car.motion()[0].x
}
fn radius(car: &Car) -> f64 {
    let t = &car.corners[0].tyre;
    t.size().free.value() - t.deflection()[0].value()
}
/// The greatest slip ratio of its wheels, driving or braking.
fn slip(car: &Car) -> f64 {
    let v = forward(car);
    (0..4).map(|n| (car.rim(n) / v - 1.0).abs()).fold(0.0, f64::max)
}

/// (b) From rest its driver asks for all the wheels will take, 0.70 of its weight, until 135 kW runs out at 8.9 m/s: by hand
/// `∫ γ m dv / (F − C_rr m g − ½ ρ C_d A v²)` is 8.16 s, inside a light pickup's published 7.5 to 9.0 s. 5 %.
#[test]
fn mech_08_the_pickup_reaches_a_hundred_in_eight_seconds() {
    let push = |v: f64| (0.70 * PICKUP.mass * G).min(PICKUP.power / v.max(0.1));
    let n = 10_000_u32;
    let dv = FAST / f64::from(n);
    let by_hand: f64 = (0..n)
        .map(|i| (f64::from(i) + 0.5) * dv)
        .map(|v| TURNING * PICKUP.mass * dv / (push(v) - ROLLING * PICKUP.mass * G - 0.5 * 1.225 * PICKUP.drag * v * v))
        .sum();
    let mut car = pickup(0.0);
    let (mut t, mut most) = (0.0, 0.0_f64);
    while forward(&car) < FAST {
        let v = forward(&car);
        let r = radius(&car);
        car.drive(push(v) * r);
        assert!(step(&mut car));
        t += DT;
        if v > 2.0 {
            most = most.max(slip(&car));
        }
        assert!(t < 20.0, "{v} m/s after 20 s");
    }
    println!("0 to 100 km/h in {t:.2} s, by hand {by_hand:.2}; {:.1} % of slip at most", most * 100.0);
    assert!((by_hand - 8.16).abs() < 0.05 * 8.16, "{by_hand}");
    assert!((t - by_hand).abs() < 0.05 * by_hand, "{t} s, by hand {by_hand}");
    assert!((7.5..9.0).contains(&t));
}

/// (a) From 100 km/h with 0.85 of its weight between its tyres and the road, shared as its axles' loads are, its brakes stopping
/// its wheels besides and its anti-lock channels in hand: by hand `(m / 2 k) ln(1 + k v² / F)`, `k = ½ ρ C_d A`, is 44.9 m, inside FMVSS 105's 38 to 48 m for such a truck. 3 %.
#[test]
fn mech_08_the_pickup_stops_from_a_hundred_in_forty_five_metres() {
    let k = 0.5 * 1.225 * PICKUP.drag;
    let force = 0.85 * PICKUP.mass * G;
    let by_hand = PICKUP.mass / (2.0 * k) * libm::log(1.0 + k * FAST * FAST / force);
    let mut car = pickup(FAST);
    car.drive(0.0);
    let mut channels = [Channel(1.0); 4];
    let (from, start) = (forward(&car), car.pose().position.x);
    let (mut t, mut most) = (0.0, 0.0_f64);
    while forward(&car) > 0.05 {
        let v = forward(&car);
        let loads: Vec<f64> = car.corners.iter().map(|c| c.tyre.load().value()).collect();
        let weight: f64 = loads.iter().sum();
        let r = radius(&car);
        for (n, channel) in channels.iter_mut().enumerate() {
            let pass = channel.pass((n < 2, 0.0), [car.rim(n), v], DT);
            car.corners[n].tyre.set_brake(NewtonMeters::new(TURNING * force * r * loads[n] / weight * pass));
        }
        assert!(step(&mut car));
        t += DT;
        if v > 5.0 {
            most = most.max(slip(&car));
        }
        assert!(t < 10.0);
    }
    // To 100 km/h from what it was going when the brakes went on.
    let distance = (car.pose().position.x - start) * (FAST / from) * (FAST / from);
    println!("{distance:.1} m in {t:.2} s, by hand {by_hand:.1}; {:.1} % of slip at most", most * 100.0);
    assert!((by_hand - 44.9).abs() < 0.03 * 44.9, "{by_hand}");
    assert!((distance - by_hand).abs() < 0.03 * by_hand, "{distance} m, by hand {by_hand}");
}

/// Flat out, a sedan settles where its 110 kW is what the air and its tyres take: a little over 200 km/h. Without the air it
/// would go on for ever.
#[test]
fn a_sedan_flat_out_is_held_by_the_air() {
    let mut c = Cars::new(Kind::Sedan, Test::Free).unwrap();
    c.hands.throttle = 1.0;
    for _ in 0..150 * RATE {
        c.step();
    }
    let v = c.reading().speed;
    let drag = 0.5 * 1.225 * Kind::Sedan.design().drag * v * v * v;
    println!("{:.0} km/h; the air takes {:.0} kW of 110", v * 3.6, drag / 1e3);
    assert!((200.0..230.0).contains(&(v * 3.6)) && (0.75..0.95).contains(&(drag / 110e3)), "{v} m/s");
}
