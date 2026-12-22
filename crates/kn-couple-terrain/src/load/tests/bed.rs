//! A tipping body's load slides out as one mass, against hand calculation (`terrain.md` §6.5).

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, JointMotion, Material, Pose, Settings, Shape, World,
};
use kn_terrain::Edit;
use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use crate::{BedLoad, Floor};

const G: f64 = 9.806_65;
/// The bed's floor, m, and the load, ticks of 625 µg: 15 t.
const LENGTH: f64 = 5.0;
const WIDTH: f64 = 2.4;
const TICKS: u64 = 24_000_000_000;

/// A bed 5 m by 2.4 on a hinge at its tail, its front wall ahead (+x), driven in its tilt; and its load, let down.
struct Rig {
    world: World,
    bed: BodyId,
    hinge: Option<JointId>,
    load: BedLoad,
    dropped: Vec<(DVec3, DVec3, Ledger)>,
}

fn rig(kind: SoilKind, hinged: bool, gravity: f64) -> Rig {
    let mut world = World::new(Settings { gravity: DVec3::new(0.0, -gravity, 0.0), ..Settings::default() });
    let shape = Shape::cuboid(DVec3::new(2.5, 0.05, 1.2));
    let bed = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::Y * 2.0))).unwrap();
    let hinge = hinged.then(|| {
        let post = Shape::cuboid(DVec3::splat(0.1));
        let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * -5.0))).unwrap();
        let mut joint = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::X * -2.5, DVec3::Z);
        joint.anchor_parent = DVec3::new(-2.5, 7.0, 0.0);
        world.add_joint(post, bed, &joint).unwrap()
    });
    let up = DVec3::Y * 0.05;
    let floor = Floor { ends: [DVec3::X * 2.5 + up, DVec3::X * -2.5 + up], up: DVec3::Y, width: Meters::new(WIDTH) };
    let mut load = BedLoad::new(7, bed, 0, floor).unwrap();
    let mut soil = Ledger::new();
    assert!(soil.add(kind, TICKS));
    assert!(load.fill(&mut world, &mut soil));
    load.open(true);
    Rig { world, bed, hinge, load, dropped: Vec::new() }
}

impl Rig {
    /// The bed's tilt, rad.
    fn tilt(&self) -> f64 {
        match self.hinge.and_then(|h| self.world.joint_motion(h)) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        }
    }

    /// Turns the bed at `rate` rad/s, stiffly.
    fn turn(&mut self, rate: f64) {
        let c = 1e9;
        let drive = Drive::Torque { torque: NewtonMeters::new(c * rate), damping: NewtonMeterSecondsPerRadian::new(c) };
        self.world.set_joint_drive(self.hinge.unwrap(), drive);
    }

    fn step(&mut self) {
        self.load.prepare(&mut self.world).unwrap();
        self.world.step();
        for c in self.load.commits(&mut self.world) {
            let Edit::Launch { kind, ticks, position, velocity } = c.edit else { panic!("{c:?}") };
            let mut soil = Ledger::new();
            assert!(soil.add(kind, u64::from(ticks)));
            let [at, v] = [position.map(|x| x.value()), velocity.map(|x| x.value())].map(DVec3::from_array);
            self.dropped.push((at, v, soil));
        }
    }

    fn fallen(&self) -> u64 {
        self.dropped.iter().map(|d| d.2.total()).sum()
    }
}

/// Raised at 3°/s, sand lets go of the steel at its friction angle, 20°; clay, stuck to 12 m² at 6 kPa besides its 12°,
/// hangs on until `m g (sin θ − cos θ tan δ) = c_a A`: `sin(θ − δ) = c_a A cos δ / (m g)`, 40.6°.
#[test]
fn sand_lets_go_at_its_friction_angle_and_clay_hangs_on() {
    let whole = 15_000.0 * G;
    let clay = 12.0_f64.to_radians();
    let stuck = clay + (6000.0 * WIDTH * LENGTH * clay.cos() / whole).asin();
    for (kind, want) in [(SoilKind::Sand, 20.0), (SoilKind::Clay, stuck.to_degrees())] {
        let mut r = rig(kind, true, G);
        r.turn(3.0_f64.to_radians());
        while !r.load.sliding() {
            r.step();
            assert!(r.tilt() < 1.2, "{kind:?} never lets go");
        }
        let at = r.tilt().to_degrees();
        eprintln!("{kind:?} lets go at {at:.2}°, by hand {want:.2}°");
        assert!((at - want).abs() < 0.1, "{kind:?} at {at}°");
    }
}

/// On a bed held at 35° gravel runs down at `g (sin θ − cos θ tan 23°)` = 2.21 m/s²: its front passes 2 m in 1.34 s. It
/// breaks off past the tail at the block's own speed, all of it to the tick, and the bed is left empty.
#[test]
fn a_load_runs_out_as_one_mass() {
    let mut r = rig(SoilKind::Gravel, true, G);
    r.load.open(false);
    r.turn(35.0_f64.to_radians());
    while r.tilt() < 35.0_f64.to_radians() {
        r.step();
    }
    r.turn(0.0);
    for _ in 0..24 {
        r.step();
    }
    assert!(!r.load.sliding(), "its gate is shut");
    r.load.open(true);
    let tilt = r.tilt();
    let a = G * (tilt.sin() - tilt.cos() * 23.0_f64.to_radians().tan());
    let mut time = 0.0;
    while r.load.stands()[0].value() < 2.0 {
        r.step();
        time += 1.0 / 240.0;
    }
    let want = (2.0 * 2.0 / a).sqrt();
    let speed = r.dropped.last().unwrap().1.length();
    eprintln!("2 m in {time:.3} s, by hand {want:.3}; leaving at {speed:.3} m/s, by hand {:.3}", a * want);
    assert!((time - want).abs() < 0.01 && (speed / (a * want) - 1.0).abs() < 0.01);
    let left = r.load.soil().total();
    assert!((TICKS / 100 * 59..TICKS / 100 * 61).contains(&left), "two of its five metres have gone");
    for _ in 0..480 {
        r.step();
    }
    assert_eq!(r.fallen(), TICKS);
    assert_eq!((r.load.soil().total(), r.load.sliding()), (0, false));
    assert_eq!(r.world.body_payload(r.bed), None);
}

/// With no gravity a free bed drawn from under its load by a force `F` for a second: whatever it does in there (nothing
/// holds sand that weighs nothing), what the bed, the load and the parcels have between them is `F t`.
#[test]
fn a_load_that_slides_and_leaves_keeps_the_momentum() {
    let mut r = rig(SoilKind::Sand, false, 0.0);
    let force = DVec3::X * 30e3;
    for _ in 0..240 {
        r.world.apply_force(r.bed, force, r.world.pose(r.bed).unwrap().position);
        r.step();
    }
    let parcels: DVec3 = r.dropped.iter().map(|d| d.1 * d.2.mass().value()).sum();
    let bed = kn_physics::MassProperties::of(&Shape::cuboid(DVec3::new(2.5, 0.05, 1.2)), &Material::STEEL).mass.value();
    let held: DVec3 = r
        .world
        .bodies()
        .map(|b| {
            let (v, w) = r.world.velocity(b).unwrap();
            let load = r.world.body_payload(b);
            let (m, c) = load.map_or((0.0, DVec3::ZERO), |p| (p.mass.value(), p.centre));
            let own = if b == r.bed { bed } else { 150.0 };
            v * own + (v + w.cross(r.world.pose(b).unwrap().rotation * c)) * m
        })
        .sum();
    let (got, want) = (parcels + held, force);
    eprintln!("{} parcels, {} left; momentum {got} against {want}", r.dropped.len(), r.load.soil().total());
    assert!(r.fallen() > 0, "none has gone");
    assert!((got - want).length() < 1e-5 * want.length(), "{got} against {want}");
}

/// A bed raised to 22° and let down with half its load gone: the rest stops on it and rides it where it stands, and the next raising lets
/// that go too, at the same angle as the whole of it.
#[test]
fn half_a_load_stops_on_a_bed_let_down() {
    let mut r = rig(SoilKind::Sand, true, G);
    r.turn(0.15);
    while r.load.stands()[1].value() > 2.5 {
        r.step();
        // Raised no further than it must be.
        if r.load.sliding() && r.tilt() > 22.0_f64.to_radians() {
            r.turn(0.0);
        }
    }
    let from = r.tilt();
    r.turn(-0.6);
    while r.tilt() > 0.0 {
        r.step();
    }
    r.turn(0.0);
    for _ in 0..240 {
        r.step();
    }
    let [front, length] = r.load.stands().map(Meters::value);
    let left = r.load.soil().mass().value();
    eprintln!("let go by {:.1}°; {left:.0} kg left, {length:.2} m from {front:.2} m", from.to_degrees());
    assert!(!r.load.sliding() && length > 0.5 && (front + length - LENGTH).abs() < 0.02);
    let rides = r.world.body_payload(r.bed).unwrap();
    assert!((rides.mass.value() - left).abs() < 1e-6 && (rides.centre.x - (2.5 - front - 0.5 * length)).abs() < 1e-9);
    r.turn(0.15);
    while !r.load.sliding() {
        r.step();
    }
    assert!((r.tilt().to_degrees() - 20.0).abs() < 0.2, "it goes again at {:.2}°", r.tilt().to_degrees());
}
