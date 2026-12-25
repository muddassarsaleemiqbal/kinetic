//! The tyres on soil: the sedan's four driven tyres on flat dense sand, its body drawn at 0.5 m/s, their thrust against
//! slip by Janosi and Hanamoto's law over each tyre's flat contact (Wong, *Theory of Ground Vehicles*, 4th ed., 2008,
//! §2.5, eq. 2.56), within TY-06's 3 % of Wong's analytical model (`tyres.md` §7); and their force skidding, locked,
//! down a slope of it they cannot hold.

use kn_math::DVec3;
use kn_physics::{Drive, ExternalKind, RowSide};
use kn_terrain_contact::{ShearLocal, SurfaceClass, grouser_side_shear};
use kn_terrain_soil::{SoilKind, strength};
use kn_tyre::patch::half_length;
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Pascals, PascalsPerMeter, Radians};

use super::car::{Car, sedan_at};
use crate::{Plane, Soil};

const STEP: f64 = 1.0 / 240.0;
/// Standard gravity (CGPM 1901), to weigh the soil.
const G: f64 = 9.806_65;
const SPEED: f64 = 0.5;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

/// Ground of `kind` at its reference state, rising toward `+x` at `angle`.
fn ground(kind: SoilKind, angle: Radians) -> Plane {
    let s = kind.params();
    let mut plane = Plane::slope(angle);
    plane.road.soil = Some(Soil {
        shear: ShearLocal {
            cohesion: s.cohesion,
            friction: s.friction,
            modulus: s.shear_modulus,
            residual: s.residual_ratio,
            adhesion: s.adhesion,
        },
        class: SurfaceClass::Deformable,
        unit_weight: PascalsPerMeter::new(s.bank_density.value() * G),
        climb: Meters::new(0.0),
    });
    plane
}

/// One tyre's thrust by hand at slip `i` on `plane`: its flat contact `l = 2a` from its deflection, its strength
/// `b l (c + σ tan φ)` and its lugs' walls, times Wong's mobilised share `1 − K / (i l) (1 − e^{−i l / K})`.
fn wong(car: &Car, k: usize, plane: &Plane, i: f64) -> f64 {
    let soil = plane.road.soil.unwrap().shear;
    let t = car.tyres.get(k).unwrap();
    let size = t.size();
    let height = (car.world.pose(t.wheel()).unwrap().position - plane.road.point).dot(plane.road.normal);
    let deflection = size.free.value() - height;
    let half = half_length(size.free, Meters::new(deflection), size.construction).value();
    // From the back of its flat to where its round tread comes down through the ground ahead, a circle's half chord.
    let climb = plane.road.soil.unwrap().climb.value();
    let front = libm::sqrt((deflection + climb) * (2.0 * size.free.value() - deflection - climb));
    let l = half + if climb > 0.0 { front } else { half };
    let b = size.tread.value();
    let sigma = Pascals::new(t.load().value() / (b * l));
    let walls = grouser_side_shear(size.lugs, Meters::new(l), soil.cohesion, sigma, soil.friction).value();
    let most = b * l * strength(soil.cohesion, sigma, soil.friction).value() + walls;
    let x = i * l / soil.modulus.value();
    most * (1.0 - (1.0 - libm::exp(-x)) / x)
}

/// The sedan on flat dense sand, drawn at 0.5 m/s by a drawbar at the ground under its centre, its four wheels driven
/// for slip near `target`: each tyre's mean thrust and slip `1 − V / (ω r)` over a second, at the patch's rolling
/// radius, against the hand thrust at that slip; in ruts whose ends ahead stand `climb` metres over their floor. Its `way` is
/// 1 ahead, and −1 backing.
fn thrust_at(target: f64, climb: f64, way: f64) {
    let mut plane = ground(SoilKind::Sand, Radians::new(0.0));
    plane.road.soil.as_mut().unwrap().climb = Meters::new(climb);
    let mut car = sedan_at(Radians::new(0.0), way * SPEED);
    let below = car.at() * DVec3::new(1.0, 0.0, 1.0);
    let side = RowSide::Body { body: car.body, force: DVec3::X, point: below, moment: DVec3::ZERO };
    let drawn = ExternalKind::Bounded { cap: 1.0e9, slope: 0.0, rate: way * SPEED };
    car.world.add_external_row(&[side], drawn).unwrap();
    let r0 = car.tyres.first().unwrap().size().free.value();
    let rate = -way * SPEED / (r0 * (1.0 - target));
    let stiff = 1.0e5;
    for hub in car.hubs.clone() {
        let drive =
            Drive::Torque { torque: NewtonMeters::new(stiff * rate), damping: NewtonMeterSecondsPerRadian::new(stiff) };
        car.world.set_joint_drive(hub, drive);
    }
    for _ in 0..steps(4.0) {
        car.step(&plane);
    }
    let n = steps(1.0);
    let (mut thrust, mut slip, mut hand) = ([0.0; 4], [0.0; 4], [0.0; 4]);
    for _ in 0..n {
        car.step(&plane);
        let v = car.world.velocity(car.body).unwrap().0.x;
        for k in 0..4 {
            let t = car.tyres.get(k).unwrap();
            let spin = -car.world.velocity(t.wheel()).unwrap().1.z;
            let i = 1.0 - v / (spin * t.state.radius);
            *thrust.get_mut(k).unwrap() += way * t.force()[0].value();
            *slip.get_mut(k).unwrap() += i;
            *hand.get_mut(k).unwrap() += wong(&car, k, &plane, i);
        }
    }
    let m = f64::from(n);
    for k in 0..4 {
        let (f, i, h) = (thrust[k] / m, slip[k] / m, hand[k] / m);
        eprintln!("tyre {k}: slip {i:.4}, thrust {f:.1} N against Wong's {h:.1} N, {:+.2} %", (f / h - 1.0) * 100.0);
        assert!((f - h).abs() < 0.03 * h, "tyre {k}: {f} against {h}");
    }
}

#[test]
fn tyre_thrust_follows_janosi_at_low_slip() {
    thrust_at(0.05, 0.0, 1.0);
}

/// Sunk 0.1 m, the tyres' contacts run half as long again, up the ground ahead of them, and at the same slip shear the sand further.
#[test]
fn sunk_tyres_pull_over_the_ground_ahead_of_them_too() {
    thrust_at(0.05, 0.1, 1.0);
}

#[test]
fn tyre_thrust_follows_janosi_at_high_slip() {
    thrust_at(0.2, 0.0, 1.0);
}

/// Backing, it pulls at a slip as it does going ahead at that slip.
#[test]
fn tyre_thrust_follows_janosi_backing() {
    thrust_at(0.2, 0.0, -1.0);
}

/// A sedan with its wheels locked on 35° of dense sand, which its tyres cannot hold: sand's 31° leaves their strength
/// short of the slope's pull. Skidding, each tyre's contact passes over the soil at the ground's speed, so the soil it
/// enters is sheared by the distance from the entry, slip `i_s = 1` (Wong 2008, §2.5), and each tyre's force up the
/// slope is its strength times `1 − K / l (1 − e^{−l / K})`, within TY-06's 3 %; the car speeds down the slope by what
/// the four leave of its weight's pull.
#[test]
fn locked_tyres_skid_down_35_degrees_of_sand_at_janosi_force() {
    let slope = Radians::new(35f64.to_radians());
    let plane = ground(SoilKind::Sand, slope);
    let mut car = super::car::sedan(slope);
    for t in &mut car.tyres {
        t.set_brake(NewtonMeters::new(5000.0));
    }
    let up = DVec3::new(libm::cos(slope.value()), libm::sin(slope.value()), 0.0);
    for _ in 0..steps(2.0) {
        car.step(&plane);
    }
    let n = steps(2.0);
    let (mut force, mut hand) = ([0.0; 4], [0.0; 4]);
    let v0 = car.world.velocity(car.body).unwrap().0.dot(up);
    for _ in 0..n {
        car.step(&plane);
        for k in 0..4 {
            let t = car.tyres.get(k).unwrap();
            *force.get_mut(k).unwrap() += t.force()[0].value();
            *hand.get_mut(k).unwrap() += wong(&car, k, &plane, 1.0);
        }
    }
    let v1 = car.world.velocity(car.body).unwrap().0.dot(up);
    let m = f64::from(n);
    for k in 0..4 {
        let (f, h) = (force[k] / m, hand[k] / m);
        eprintln!("tyre {k}: {f:.1} N up the slope against Wong's {h:.1} N, {:+.2} %", (f / h - 1.0) * 100.0);
        assert!((f - h).abs() < 0.03 * h, "tyre {k}: {f} against {h}");
    }
    let g = car.world.settings().gravity.length();
    let held: f64 = hand.iter().sum::<f64>() / m;
    let a = (v1 - v0) / (f64::from(n) * STEP);
    let expected = -(g * libm::sin(slope.value()) - held / super::car::MASS);
    eprintln!("acceleration {a:.4} m/s² against {expected:.4} m/s²");
    assert!((a - expected).abs() < 0.03 * expected.abs(), "{a} against {expected}");
}
