//! VH-02, steady cornering (`tyres-tracks-rail.md` §5.1, after ISO 4138): the test sedan with 60 % of its weight on
//! the front axle, its front wheels set at a fixed steer, driven round at steady speeds. The steer it needs beyond
//! the Ackermann angle `L / R` is the front axle's slip angle less the rear's, `δ = L / R + α_f − α_r`, each the slip
//! at which its two tyres' brushes give the lateral force the steady turn puts on that axle (Gillespie, *Fundamentals
//! of Vehicle Dynamics*, SAE, 1992, §6; Milliken and Milliken, *Race Car Vehicle Dynamics*, SAE, 1995, ch. 5). That
//! force comes from the whole car's balance, centripetal force across it and no yaw moment, with the tyres'
//! longitudinal forces (rolling resistance and the drive that holds the speed) and their turn torques (the path's
//! curvature is turn slip, §336) as the run left them: the textbook split `m_f a_y` leaves those out, which here moves
//! the axles' forces by 0.7 % (`docs/decisions.md` §287). Its
//! small-slip limit is the understeer gradient `K = m_f / C_f − m_r / C_r` (Gillespie eq. 6-12), printed for the lab.

use kn_math::DVec3;
use kn_physics::Drive;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Pascals, Radians};

use kn_tyre::brush::Slip;
use kn_tyre::load::Camber;

use super::car::{KNUCKLE, Layout, MASS, TRACK, WHEEL, WHEELBASE, build};
use crate::Plane;

const STEP: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
const FRONT: f64 = 0.6;
const STEER: f64 = 2.0 * core::f64::consts::PI / 180.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// What a run round a circle gives: the car's mean speed and yaw rate over the last two seconds of ten, and the
/// lateral force each axle's tyres must carry by the steady balance at the end.
struct Run {
    speed: f64,
    yaw: f64,
    height: f64,
    /// The front and rear axles' lateral forces, each along its own wheels' across direction, newtons.
    axles: [f64; 2],
    /// The front and rear axles' camber thrust as equivalent slip, `k_γ sin γ` along the same directions, their two
    /// wheels' mean: the body's roll leans both axles out, and its static pitch leans the steered wheels a little more.
    cambers: [f64; 2],
    /// How far behind their patches' middles the front and rear tyres' sideways forces come in, their two wheels' mean.
    trails: [f64; 2],
}

/// The bodies' masses and centre: the sprung body, then each corner's knuckle and wheel.
fn centre(car: &super::car::Car) -> DVec3 {
    let mut sum = car.at() * (MASS - 4.0 * (WHEEL + KNUCKLE));
    for t in &car.tyres {
        let wheel = car.world.pose(t.wheel).unwrap().position;
        // The knuckle shares the wheel's centre (`car::build`).
        sum += wheel * (WHEEL + KNUCKLE);
    }
    sum / MASS
}

/// The axles' lateral forces the steady turn needs, by hand: the whole car's centripetal force `m Ω × v` across it and
/// no yaw moment about its centre (Gillespie 1992, §6), with each tyre's longitudinal force (its rolling resistance,
/// and the rear drive that holds the speed) taken as the run left it, at the point its rows act.
fn axle_forces(car: &super::car::Car) -> ([f64; 2], [f64; 2]) {
    let cg = centre(car);
    let (_, spin) = car.world.velocity(car.body).unwrap();
    let yaw = DVec3::Y * spin.dot(DVec3::Y);
    let mut momentum = car.world.velocity(car.body).unwrap().0 * (MASS - 4.0 * (WHEEL + KNUCKLE));
    let mut across = [DVec3::ZERO; 2];
    let mut at = [DVec3::ZERO; 2];
    let mut cambers = [0.0; 2];
    let (mut lateral, mut moment) = (0.0, 0.0);
    let side = car.world.pose(car.body).unwrap().rotation * DVec3::Z;
    for (i, t) in car.tyres.iter().enumerate() {
        let pose = car.world.pose(t.wheel).unwrap();
        momentum += car.world.velocity(t.wheel).unwrap().0 * (WHEEL + KNUCKLE);
        let axle = pose.rotation * DVec3::Z;
        let forward = DVec3::Y.cross(axle).normalize();
        let down = (DVec3::Y - axle * DVec3::Y.dot(axle)).normalize();
        let point = pose.position - down * t.state.radius;
        let along = forward * t.state.force[0];
        lateral -= along.dot(side);
        moment -= (point - cg).cross(along).y;
        // The tread's turn torque about the road's normal: the path's curvature is turn slip too.
        moment -= t.state.turn;
        let a = i / 2;
        *across.get_mut(a).unwrap() = forward.cross(DVec3::Y);
        // The sideways force comes in its trail behind.
        *at.get_mut(a).unwrap() += (point - forward * t.state.trail) / 2.0;
        let lean = Radians::new(libm::asin(-axle.dot(DVec3::Y)));
        *cambers.get_mut(a).unwrap() += Camber::of(t.size().construction).slip(lean) / 2.0;
    }
    lateral += yaw.cross(momentum).dot(side);
    // `f_f c_f + f_r c_r = lateral`, `f_f m_f + f_r m_r = moment`: Cramer's rule.
    let c = across.map(|d| d.dot(side));
    let m = [0, 1].map(|a| (at[a] - cg).cross(across[a]).y);
    let det = c[0] * m[1] - c[1] * m[0];
    ([(lateral * m[1] - c[1] * moment) / det, (c[0] * moment - lateral * m[0]) / det], cambers)
}

/// The car driven round at `speed`.
fn round(speed: f64) -> Run {
    let road = Plane::slope(Radians::new(0.0));
    let mut car = build(Radians::new(0.0), speed, Layout { front: FRONT, steer: STEER, camber: 0.0 });
    let (mut v, mut yaw, mut n) = (0.0, 0.0, 0.0);
    for k in 0..steps(10.0) {
        // The rear wheels driven as through an open differential: the same torque on each, set from the speed's error
        // (a governor, 1 kN·m per m/s), so neither is held to the other's rate as a locked axle would.
        let (lin, _) = car.world.velocity(car.body).unwrap();
        let torque = -1000.0 * (speed - libm::hypot(lin.x, lin.z));
        for &hub in car.hubs.get(2..).unwrap() {
            let zero = NewtonMeterSecondsPerRadian::new(0.0);
            car.world.set_joint_drive(hub, Drive::Torque { torque: NewtonMeters::new(torque), damping: zero });
        }
        car.step(&road);
        if k >= steps(8.0) {
            let (lin, ang) = car.world.velocity(car.body).unwrap();
            v += libm::hypot(lin.x, lin.z);
            yaw += ang.dot(DVec3::Y);
            n += 1.0;
        }
    }
    let (axles, cambers) = axle_forces(&car);
    let trail = |k: usize| (car.tyres[k].state.trail + car.tyres[k + 1].state.trail) / 2.0;
    Run { speed: v / n, yaw: yaw / n, height: centre(&car).y, axles, cambers, trails: [trail(0), trail(2)] }
}

/// The slip angle at which an axle's two tyres, carrying `share` of the weight with `transfer` moved from the inner
/// to the outer, give the lateral force `force` between them (each tyre's own brush, `law` at `pressure`), found by
/// bisection on the brush's force, less the camber thrust's equivalent slip `camber` along the force's line.
fn axle_slip(
    law: &kn_tyre::load::LoadLaw,
    pressure: Pascals,
    share: f64,
    force: f64,
    transfer: f64,
    camber: f64,
) -> f64 {
    let load = MASS * share * G / 2.0;
    let lateral = |tan: f64, fz: f64| {
        let brush = law.brush(Newtons::new(fz), pressure, kn_units::Meters::new(0.05), 1.0);
        brush.force(Slip { x: 0.0, y: tan }, Newtons::new(fz), 1.0).force[1].value().abs()
    };
    let (mut lo, mut hi) = (0.0, 0.2);
    for _ in 0..80 {
        let mid = (lo + hi) / 2.0;
        if lateral(mid, load + transfer) + lateral(mid, load - transfer) < force.abs() { lo = mid } else { hi = mid }
    }
    // The brush's slip along the force is the slip angle's plus the camber's: `tan α = σ + k_γ sin γ` with both read
    // along the force's own line (`force` and `camber` share a sign where the lean pushes with the force).
    libm::atan((lo + hi) / 2.0 - camber * force.signum())
}

#[test]
fn a_sedan_cornering_steady_needs_the_steer_the_bicycle_model_gives() {
    let size = *build(Radians::new(0.0), 0.0, Layout { front: FRONT, steer: 0.0, camber: 0.0 }).tyres[0].size();
    let pressure = Pascals::new(size.placard.value());
    let mut points = Vec::new();
    for speed in [5.0, 8.0, 11.0] {
        let run = round(speed);
        let (v, yaw, height, [front_force, rear_force]) = (run.speed, run.yaw, run.height, run.axles);
        let [front_camber, rear_camber] = run.cambers;
        let ay = v * yaw;
        let extra = STEER - WHEELBASE * yaw / v;
        // The load moved across, on each side: the roll moment `m a_y h` over the track, shared by the axles as their
        // springs are (each corner sprung in proportion to its load, so the front takes `FRONT` of it).
        let moved = MASS * ay * height / TRACK;
        let front = axle_slip(&size.load, pressure, FRONT, front_force, FRONT * moved, front_camber);
        let rear = axle_slip(&size.load, pressure, 1.0 - FRONT, rear_force, (1.0 - FRONT) * moved, rear_camber);
        // Round a bend of radius `R` a tread bends to it as well as slipping: the brush's `F = C_α a / (3 R)`, the slip of
        // its trail over `R` (`c ∫ (a² − x²) / 2R dx` over `2 c a²`).
        let bend = |trail: f64| trail * yaw / v;
        let hand = (front - bend(run.trails[0])) - (rear - bend(run.trails[1]));
        println!(
            "VH-02 at {v:.3} m/s: radius {:.2} m, a_y {:.4} g, steer beyond Ackermann {:.4} deg, by hand {:.4} deg",
            v / yaw,
            ay / G,
            extra.to_degrees(),
            hand.to_degrees()
        );
        points.push((ay, extra, hand));
    }
    // What the hand sum leaves out: the moment of one axle's two lateral forces being unequal (their difference times
    // the steer's sine times half the track, about 0.1 % of an axle's force) and each wheel's own path angle about the
    // axle's (`± t / 2R` of it, ±1 %, which the brush's curvature turns into well under 0.1 %): 1 % covers both.
    for &(ay, extra, hand) in &points {
        assert!((extra - hand).abs() <= 0.01 * hand.abs(), "at {ay} m/s²: {extra} against {hand}");
    }
    let linear = |share: f64| {
        let load = Newtons::new(MASS * share * G / 2.0);
        MASS * share / (2.0 * size.load.cornering_stiffness(load, pressure).value())
    };
    let gradient = linear(FRONT) - linear(1.0 - FRONT);
    println!("VH-02 understeer gradient at small slip, by hand: {:.3} deg/g", (gradient * G).to_degrees());
}
