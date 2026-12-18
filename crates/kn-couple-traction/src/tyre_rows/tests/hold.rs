//! VH-05, the slope hold (`tyres-tracks-rail.md` §5.1; `tyres.md` L3): a braked sedan on 20° asphalt, left alone and
//! then rocked (1.5 kN·m of pitch at 1.3 Hz and 800 N along the slope at 2.1 Hz). Rocked, the body sways about 7 mm
//! either way along the slope on its suspension and tyres, as a real car does; so creep is read between 10 s and 70 s
//! into the rocking, which fall at the same phase of both (78 and 126 whole cycles apart), and the total against the
//! mean of the last 10 s, one whole period of both.

use kn_math::DVec3;
use kn_units::{NewtonMeters, Radians};

use super::car::{Car, sedan};
use crate::Plane;

const STEP: f64 = 1.0 / 240.0;
/// The first settle: the car dropped onto its tyres has stopped bouncing (1.2 Hz at 0.3 of critical decays by
/// `e^(−0.3·2π·1.2·t)`, below 1e-3 by 2 s).
const SETTLE: f64 = 2.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// The car's travel up the slope from `from`.
fn along(car: &Car, from: DVec3, up: DVec3) -> f64 {
    (car.at() - from).dot(up)
}

/// Rocks the body `t` seconds into the rocking: the pitch couple as two equal and opposite forces a metre either side
/// of its centre, and the push along the slope through the centre.
fn rock(car: &mut Car, t: f64, up: DVec3) {
    let pose = car.world.pose(car.body).unwrap();
    let normal = pose.rotation * DVec3::Y;
    let couple = 1500.0 * libm::sin(2.0 * core::f64::consts::PI * 1.3 * t) / 2.0;
    let push = 800.0 * libm::sin(2.0 * core::f64::consts::PI * 2.1 * t);
    let centre = pose.position;
    car.world.apply_force(car.body, normal * couple, centre + up);
    car.world.apply_force(car.body, -normal * couple, centre - up);
    car.world.apply_force(car.body, up * push, centre);
}

/// What a parked car did: its travel up the slope at rest after the first settle, then `RUN` seconds later; with
/// rocking from the settle on, also 10 s into it, and its mean over the last 10 s (one whole period of both rockings,
/// so the sway averages out and only where it rests is left).
struct Parked {
    settled: f64,
    ten: f64,
    end: f64,
    mean: f64,
}

const RUN: f64 = 70.0;

/// Parks a sedan on 20° with `brakes` (front, rear), left alone or rocked once it has settled.
fn park(brakes: [f64; 2], rocked: bool) -> Parked {
    let slope = Radians::new(20f64.to_radians());
    let road = Plane::slope(slope);
    let mut car = sedan(slope);
    for (i, t) in car.tyres.iter_mut().enumerate() {
        let torque = if i < 2 { brakes[0] } else { brakes[1] };
        t.set_brake(NewtonMeters::new(torque));
    }
    let up = DVec3::new(libm::cos(slope.value()), libm::sin(slope.value()), 0.0);
    let start = car.at();
    for _ in 0..steps(SETTLE) {
        car.step(&road);
    }
    let settled = along(&car, start, up);
    let (mut ten, mut sum) = (settled, 0.0);
    let (last, window) = (steps(RUN), steps(10.0));
    for k in 0..last {
        if rocked {
            rock(&mut car, f64::from(k) * STEP, up);
        }
        // Rocked, the car must be kept awake (L3); left alone, it may sleep.
        car.step(&road);
        let at = along(&car, start, up);
        if k + 1 == window {
            ten = at;
        }
        if k + window >= last {
            sum += at;
        }
    }
    Parked { settled, ten, end: along(&car, start, up), mean: sum / f64::from(window) }
}

/// Brakes set well past the hold: the weight along the slope, `m g sin 20° = 5.0 kN` at a 0.31 m rolling radius, needs
/// 1.6 kN·m across the four wheels; L3 sets them hard, as a parked car's are, so 1.5 kN·m at each with all four, and
/// the same 6 kN·m on the rear pair alone.
const ALL: [f64; 2] = [1500.0, 1500.0];
const REAR: [f64; 2] = [0.0, 3000.0];

#[test]
fn a_braked_sedan_left_on_twenty_degrees_does_not_drift() {
    let p = park(ALL, false);
    let drift = (p.end - p.settled).abs();
    assert!(drift < 0.5e-3, "drift {drift:e} m");
}

#[test]
fn a_braked_sedan_rocked_on_twenty_degrees_creeps_less_than_the_bench_allows() {
    for brakes in [ALL, REAR] {
        let p = park(brakes, true);
        let creep = (p.end - p.ten).abs();
        assert!(creep <= 0.05e-3, "brakes {brakes:?}: creep {creep:e} m in a minute");
        let total = (p.mean - p.settled).abs();
        assert!(total <= 1e-3, "brakes {brakes:?}: total {total:e} m");
    }
}
