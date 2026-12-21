//! VH-03, the dry stop (`tyres-tracks-rail.md` §5.1, after FMVSS 135 and ECE R13): a sedan braked from 100 km/h on
//! dry asphalt. The bench gives 36–41 m with ABS. ABS waits for its tone-ring loop (machines); this is the stop with
//! the wheels locked, which the tyre alone sets, and the stop an ideal ABS would make, held at the peak.
//!
//! The hand calculation: locked, each patch slides at the car's speed `v`, so its friction is `μ_x(F_z) · r(v)`, the
//! tyre's load law (`kn_tyre::load::LoadLaw::friction_at`) times Savkoor's fall (`kn_tyre::brush::Savkoor`). The
//! deceleration `a` moves `m a h / L` of load from the rear axle to the front, `h` the centre of mass's height as the
//! settled car stands, so `m a = Σ μ_x(F_i(a)) r(v) F_i(a)`, solved at each speed by fixed point; the distance is
//! `∫ v / a(v) dv` from rest to 100 km/h. The simulated car pitches into the stop on its 1.2 Hz suspension, which the
//! steady transfer leaves out; at 0.3 of critical its overshoot is `e^(−0.3π/√(1−0.09))` = 37 % of a load change that
//! moves the summed friction by under 1 % (the load law's fall over this transfer), so the two agree to 2 %.
//!
//! The bench: held at the tyres' own peak at each speed (`kn_tyre::brush::Brush::peak`), the hand calculation gives the shortest stop any ABS could make. NHTSA's ABS
//! rule asks an ABS to use at least 75 % of the adhesion (Snyder et al., DOT HS 809 747, 2005), so a stop in
//! the bench's 36–41 m needs the peak stop between `0.75 × 36` = 27 m and 41 m; and the locked stop, at about three
//! quarters of the peak, must be longer than any ABS stop in the bench.

use kn_math::DVec3;
use kn_tyre::brush::{Axis, Savkoor};
use kn_tyre::size::Generated;
use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Radians};

use super::car::{CG, KNUCKLE, MASS, WHEEL, WHEELBASE, sedan_at};
use crate::Plane;

const STEP: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
/// 100 km/h.
const START: f64 = 100.0 / 3.6;
/// The car rolls free this long before the brakes go on: dropped at its free radius, it has settled on its springs.
const SETTLE: f64 = 2.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// The hand calculation's stopping distance from `speed` for a car of the sedan's mass and wheelbase with its centre
/// of mass `height` above the road, `friction` its tyres' at a load and a speed.
fn by_hand(speed: f64, height: f64, friction: impl Fn(f64, f64) -> f64) -> f64 {
    let decel = |v: f64| {
        let mut a = G;
        for _ in 0..100 {
            let shift = MASS * a * height / WHEELBASE / 2.0;
            let wheel = |load: f64| friction(load, v) * load;
            let front = MASS * G / 4.0 + shift;
            let rear = MASS * G / 4.0 - shift;
            a = 2.0 * (wheel(front) + wheel(rear)) / MASS;
        }
        a
    };
    let n = 2000_u32;
    let dv = speed / f64::from(n);
    (0..n)
        .map(|i| {
            let (v0, v1) = (f64::from(i) * dv, f64::from(i + 1) * dv);
            let vm = (v0 + v1) / 2.0;
            vm / decel(vm) * dv
        })
        .sum()
}

/// The friction of a tyre of size `size` at a load and a speed, its wheel locked.
fn locked(size: &Generated) -> impl Fn(f64, f64) -> f64 {
    |load, v| size.load.friction_at(Newtons::new(load))[0] * Savkoor::DRY.ratio(MetersPerSecond::new(v))
}

/// The friction of a tyre of size `size` at a load and a speed, held at its peak.
fn peak(size: &Generated) -> impl Fn(f64, f64) -> f64 {
    |load, v| {
        let load = Newtons::new(load);
        let brush = size.load.brush(load, size.placard, Meters::new(0.07), 1.0);
        brush.peak(load, &Savkoor::DRY, MetersPerSecond::new(v), Axis::Along)
    }
}

#[test]
fn a_sedan_locked_from_a_hundred_stops_where_its_tyres_say_and_its_peak_allows_the_benchs_abs_stop() {
    let road = Plane::slope(Radians::new(0.0));
    let mut car = sedan_at(Radians::new(0.0), START);
    for _ in 0..steps(SETTLE) {
        car.step(&road);
    }
    // The centre of mass's height as the car stands: the sprung body and, at each hub, its wheel and knuckle.
    let unsprung = WHEEL + KNUCKLE;
    let hubs: f64 = car.tyres.iter().map(|t| car.world.pose(t.wheel).unwrap().position.y).sum();
    let height = ((MASS - 4.0 * unsprung) * car.at().y + unsprung * hubs) / MASS;
    assert!(height > 0.0 && height < CG, "height {height}");
    let (v, _) = car.world.velocity(car.body).unwrap();
    let speed = v.x;
    let start = car.at();
    for t in &mut car.tyres {
        t.set_brake(NewtonMeters::new(5000.0));
    }
    let mut time = 0.0;
    while car.world.velocity(car.body).unwrap().0.x > 0.01 && time < 10.0 {
        car.step(&road);
        time += STEP;
    }
    let travelled = (car.at() - start).dot(DVec3::X);
    // From the speed it braked at (rolling resistance slowed it a little over the settle) to 100 km/h, at the same
    // friction: distance as the square of the speed.
    let distance = travelled * (START / speed) * (START / speed);
    let size = *car.tyres[0].size();
    let scale = (START / speed) * (START / speed);
    let hand = by_hand(speed, height, locked(&size)) * scale;
    let peak = by_hand(speed, height, peak(&size)) * scale;
    println!(
        "VH-03 braked at {speed:.3} m/s, stopped in {travelled:.2} m ({time:.2} s), {distance:.2} m from 100 km/h; by \
         hand {hand:.2} m locked, {peak:.2} m held at the peak; centre {height:.3} m up"
    );
    assert!((distance - hand).abs() <= 0.02 * hand, "simulated {distance} m, by hand {hand} m");
    assert!((0.75 * 36.0..=41.0).contains(&peak), "held at the peak {peak} m");
    assert!(distance > 41.0, "locked {distance} m");
}
