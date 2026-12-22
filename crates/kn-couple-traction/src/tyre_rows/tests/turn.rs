//! L6, parking steer (`tyres.md` §7): a braked 205/55R16 under 4 kN, steered at a standstill about a vertical axis
//! through its patch, as a kingpin with no scrub would turn it. The tread twists and then slips at the bore torque
//! `(3π / 16) μ F_z a_eq` (Johnson, *Contact Mechanics*, 1985, §8.3), within L6's 15 %; it holds that torque while it
//! stands, and steered back the other way it meets the same torque the other way.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Settings,
    Shape, World,
};
use kn_tyre::patch::half_length;
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonSecondsPerMeter,
    Pascals, PascalsPerMeter, Radians,
};

use kn_terrain_contact::{ShearLocal, SurfaceClass};
use kn_terrain_soil::{SoilKind, strength};

use crate::{Plane, Soil, Tyre};

const STEP: f64 = 1.0 / 240.0;
/// The steer's rate, rad/s: a driver's slow turn of the wheel at the kerb.
const RATE: f64 = 0.2;
/// The mass the tyre carries with its wheel.
const MASS: f64 = 408.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

fn body(w: &mut World, mass: f64, pose: Pose) -> BodyId {
    // A block of steel's density.
    let shape = Shape::cuboid(DVec3::splat(libm::cbrt(mass / 7850.0)));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [KilogramMetersSquared::new(0.6 * mass / 20.0); 3],
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

struct Rig {
    world: World,
    tyre: Tyre,
    steer: JointId,
}

/// A wheel on a fork that slides up and down a carriage, which turns about a vertical axis through the wheel's centre
/// on a fixed base: the tyre carries the fork's and the wheel's weight, braked.
fn rig() -> Rig {
    let mut world = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("205/55R16 91V").unwrap(), None).unwrap();
    let centre = DVec3::new(0.0, size.free.value(), 0.0);
    let at = Pose { position: centre, rotation: kn_math::DQuat::IDENTITY };
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let base = world.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::IDENTITY)).unwrap();
    world.set_group(base, 1);
    let carriage = body(&mut world, 10.0, at);
    let fork = body(&mut world, MASS - 20.0, at);
    let wheel = body(&mut world, 20.0, at);
    let hinge = |axis| JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, axis);
    let steer = world.add_joint(base, carriage, &JointDesc { anchor_parent: centre, ..hinge(DVec3::Y) }).unwrap();
    let slide = JointKind::Slider { limits: Some([Meters::new(-0.3), Meters::new(0.3)]) };
    // A damper on the fork's slide, 0.3 of critical on the tyre's spring (a suspension's, Gillespie 1992, ch. 5), so the
    // load settles: the tyre itself has no radial damping.
    let k = size.spring.stiffness(size.placard);
    let damper = Compliance {
        linear_damping: NewtonSecondsPerMeter::new(2.0 * 0.3 * libm::sqrt(k * MASS)),
        ..Compliance::default()
    };
    let sliding = JointDesc::new(slide, DVec3::ZERO, DVec3::ZERO, DVec3::Y).with_compliance(damper);
    world.add_joint(carriage, fork, &sliding).unwrap();
    let hub = world.add_joint(fork, wheel, &hinge(DVec3::Z)).unwrap();
    let mut tyre = Tyre::new(&mut world, (wheel, hub), DVec3::Z, size, size.placard).unwrap();
    tyre.set_brake(NewtonMeters::new(2000.0));
    Rig { world, tyre, steer }
}

impl Rig {
    /// Steers at `rate` rad/s as a stiff servo would, for `seconds`.
    fn steer(&mut self, rate: f64, seconds: f64, road: &Plane) {
        let stiff = 1.0e6;
        let drive =
            Drive::Torque { torque: NewtonMeters::new(stiff * rate), damping: NewtonMeterSecondsPerRadian::new(stiff) };
        self.world.set_joint_drive(self.steer, drive);
        for _ in 0..steps(seconds) {
            assert!(self.tyre.prepare(&mut self.world, road));
            self.world.step();
            self.tyre.finish(&self.world);
        }
    }

    /// The bore torque by hand: Johnson's `(3π / 16) μ F_z a_eq` under the load the tyre carries, its patch `2a × b`
    /// from its deflection, `μ` the mean of its brush's two coefficients on the reference road.
    fn bore(&self) -> f64 {
        let size = self.tyre.size();
        let load = self.tyre.load();
        let deflection = size.free.value() - self.world.pose(self.tyre.wheel()).unwrap().position.y;
        let half = half_length(size.free, Meters::new(deflection), size.construction);
        let [mx, my] = size.load.brush(load, size.placard, half, 1.0).friction;
        let a_eq = libm::sqrt(2.0 * half.value() * size.tread.value() / core::f64::consts::PI);
        3.0 * core::f64::consts::PI / 16.0 * (mx + my) / 2.0 * load.value() * a_eq
    }
}

#[test]
fn a_tyre_steered_at_a_standstill_slips_at_its_bore_torque() {
    let road = Plane::slope(Radians::new(0.0));
    let mut r = rig();
    r.steer(0.0, 3.0, &road);
    assert!((r.tyre.load().value() - MASS * 9.806_65).abs() < 0.01 * MASS * 9.806_65, "{:?}", r.tyre.load());
    // 2° of steer twist the tyre and no more: by hand 2.9 kN·m a radian (`docs/decisions.md` §736).
    r.steer(RATE, 0.174_5, &road);
    let soft = r.tyre.turn_torque().value().abs() / 0.034_9;
    eprintln!("L6: {soft:.0} N·m a radian");
    assert!((soft / 2_900.0 - 1.0).abs() < 0.1, "{soft} N·m a radian");
    // 11.5° one way in all, past the twist's 4°.
    r.steer(RATE, 0.825_5, &road);
    let (one, hand) = (r.tyre.turn_torque().value(), r.bore());
    r.steer(0.0, 1.0, &road);
    let held = r.tyre.turn_torque().value();
    // Back through the middle to 11.5° the other way.
    r.steer(-RATE, 2.0, &road);
    let other = r.tyre.turn_torque().value();
    eprintln!(
        "L6: {one:.1} N·m turning, {held:.1} N·m held, {other:.1} N·m turned back, against the bore torque {hand:.1} N·m"
    );
    assert!(one < 0.0 && other > 0.0, "the tread turns against the steer: {one}, {other}");
    assert!((one.abs() - hand).abs() < 0.15 * hand, "{one} against {hand}");
    assert!((held - one).abs() < 0.01 * hand, "held {held} against {one}");
    assert!((other.abs() - one.abs()).abs() < 0.01 * hand, "{other} against {one}");
}

/// The same on flat dense sand: the soil's strength is uniform over the patch, so the tread slips at the
/// uniform-pressure disc's `(2/3) τ A a_eq`, `τ A` the contact's Mohr–Coulomb strength `b l (c + σ tan φ)` (the
/// 205/55R16 has no lugs).
#[test]
fn a_tyre_steered_at_a_standstill_on_sand_slips_at_the_soils_disc_torque() {
    let s = SoilKind::Sand.params();
    let mut road = Plane::slope(Radians::new(0.0));
    road.road.soil = Some(Soil {
        shear: ShearLocal {
            cohesion: s.cohesion,
            friction: s.friction,
            modulus: s.shear_modulus,
            residual: s.residual_ratio,
            adhesion: s.adhesion,
        },
        class: SurfaceClass::Deformable,
        unit_weight: PascalsPerMeter::new(s.bank_density.value() * 9.806_65),
        climb: Meters::new(0.0),
    });
    let mut r = rig();
    r.steer(0.0, 3.0, &road);
    r.steer(RATE, 1.0, &road);
    let size = r.tyre.size();
    let deflection = size.free.value() - r.world.pose(r.tyre.wheel()).unwrap().position.y;
    let l = 2.0 * half_length(size.free, Meters::new(deflection), size.construction).value();
    let area = l * size.tread.value();
    let sigma = Pascals::new(r.tyre.load().value() / area);
    let hand =
        2.0 / 3.0 * area * strength(s.cohesion, sigma, s.friction).value() * libm::sqrt(area / core::f64::consts::PI);
    let torque = r.tyre.turn_torque().value();
    eprintln!("L6 on sand: {torque:.1} N·m against the disc's {hand:.1} N·m");
    assert!((torque.abs() - hand).abs() < 0.15 * hand, "{torque} against {hand}");
}
