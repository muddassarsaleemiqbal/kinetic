//! A yard tug and its semi-trailer: the tug backs its fifth wheel onto the trailer's kingpin, which its cheeks lead home,
//! locks on it, draws the trailer off, lets go of it, and does it again (`kn-couple-rigging`).

use kn_couple_rigging::{Coupling, Event, Eye, Grade, Hold, Jaw, State};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    Assembly, BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, Material, Part, Pose, Shape, World,
};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, Newtons, Radians};

use crate::look::Look;
use crate::sim::Lab;

/// The kingpin's middle over the ground and where the fifth wheel stands on the tug, m.
const PIN: f64 = 1.1;
const SEAT: f64 = -1.2;
/// The wheels' radius and half their width, m.
const WHEEL: (f64, f64) = (0.45, 0.12);
/// The kingpin's radius: 2 inches across.
const NECK: f64 = 0.0254;
/// How far the tug first stands ahead of the trailer and to one side, m.
const AHEAD: f64 = 2.5;
const ASIDE: f64 = 0.08;
/// Each driven wheel's torque per rad/s it is short of its speed.
const PULL: f64 = 3000.0;

/// What the tug is about, and how fast it goes doing it.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Doing {
    Backing,
    Drawing,
    Standing,
    Leaving,
}

impl Doing {
    /// Its speed forward, m/s, and how long it lasts, s.
    const fn how(self) -> (f64, f64) {
        match self {
            Self::Backing => (-0.5, f64::INFINITY),
            Self::Drawing => (1.5, 6.0),
            Self::Standing => (0.0, 2.0),
            Self::Leaving => (0.8, 3.0),
        }
    }

    const fn next(self) -> Self {
        match self {
            Self::Backing => Self::Drawing,
            Self::Drawing => Self::Standing,
            Self::Standing => Self::Leaving,
            Self::Leaving => Self::Backing,
        }
    }
}

/// The two and their coupling.
pub(crate) struct Yard {
    pub(crate) coupling: Coupling,
    driven: [JointId; 2],
    doing: Doing,
    since: f64,
}

impl Yard {
    /// What it does, in the HUD's words.
    pub(crate) fn words(&self) -> String {
        let (all, _) = self.coupling.load();
        let of = self.coupling.grade.body.value() / 1e3;
        match self.coupling.state() {
            State::Open { ready: true } => "open".into(),
            State::Open { ready: false } => "let go, the pin still in it".into(),
            State::Shut(_) => format!("locked, {:.1} kN on its pin of the {of:.0} it breaks at", all.value() / 1e3),
            State::Failed => "BROKEN".into(),
        }
    }

    fn step(&mut self, world: &mut World) {
        let event = self.coupling.step(world);
        self.since += world.settings().step.value();
        let (speed, lasts) = self.doing.how();
        let turn = match self.doing {
            Doing::Backing => matches!(event, Ok(Some(Event::Latched))),
            Doing::Standing => self.since > lasts && self.coupling.release(world).is_ok(),
            _ => self.since > lasts,
        };
        if turn {
            (self.doing, self.since) = (self.doing.next(), 0.0);
        }
        let rate = -speed / WHEEL.0;
        let drive =
            Drive::Torque { torque: NewtonMeters::new(PULL * rate), damping: NewtonMeterSecondsPerRadian::new(PULL) };
        for wheel in self.driven {
            world.set_joint_drive(wheel, drive);
        }
    }
}

/// Steps every yard's tug and coupling, after the world.
pub(crate) fn work(lab: &mut Lab) {
    let Lab { world, readouts, .. } = lab;
    for yard in &mut readouts.yards {
        yard.step(world);
    }
}

/// A steel box from its size and middle, `share` as heavy as steel.
fn boxed(size: [f64; 3], at: [f64; 3], share: f64) -> (Part, Material) {
    let density = Material::STEEL.density * share;
    (Part::new(Shape::cuboid(DVec3::from_array(size)), DVec3::from_array(at)), Material { density, ..Material::STEEL })
}

/// Hangs a wheel on `body` at `at`, given in the frame of `body`'s parts, whose own pose in it is `own`.
fn wheel(lab: &mut Lab, (body, own): (BodyId, Pose), base: DVec3, at: DVec3) -> Option<JointId> {
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let shape = Shape::Cylinder { half_length: Meters::new(WHEEL.1), radius: Meters::new(WHEEL.0) };
    let hub = lab.add(BodyDesc::dynamic(shape, Material::RUBBER, Pose::new(base + at, turn)), Look::Striped)?;
    let mut axle = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    axle.anchor_parent = own.inverse().transform_point(at);
    axle.frame_parent = own.rotation.conjugate() * turn;
    lab.world.add_joint(body, hub, &axle).ok()
}

/// Adds a body of `parts` standing at `base`; it, and its own pose in the frame they are given in.
fn add(lab: &mut Lab, parts: &[(Part, Material)], base: DVec3) -> Option<(BodyId, Pose)> {
    let made = Assembly::of(parts)?;
    let like = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(base));
    let body = lab.add_parts(&made, &like)?;
    Some((body, Pose::at(base).inverse().compose(&lab.world.pose(body)?)))
}

/// Builds both on the ground at `at`.
pub(super) fn yard(lab: &mut Lab, at: DVec3) -> Option<()> {
    let jaw = Jaw {
        seat: DVec3::new(SEAT, PIN, 0.0),
        mouth: DVec3::NEG_X,
        up: DVec3::Y,
        ahead: DVec3::X,
        depth: Meters::new(0.35),
        gape: Meters::new(0.35),
        catch: Meters::new(8e-3),
        tilt: Radians::new(0.12),
    };
    // The tug: chassis and cab; the plate on its bearings, a slab under the two cheeks.
    let base = at + DVec3::new(AHEAD, 0.0, ASIDE);
    let hull = [boxed([4.2, 0.25, 1.0], [0.0, 0.75, 0.0], 0.45), boxed([1.3, 1.8, 2.0], [1.6, 1.8, 0.0], 0.05)];
    let tug = add(lab, &hull, base)?;
    let mut plate: Vec<(Part, Material)> = jaw
        .cheeks(Meters::new(NECK), Meters::new(0.08), Meters::new(0.1))
        .into_iter()
        .map(|p| (p, Material::STEEL))
        .collect();
    plate.push(boxed([0.8, 0.05, 0.9], [SEAT, PIN - 0.095, 0.0], 0.6));
    let plate = add(lab, &plate, base)?;
    let mut bearings = JointDesc::new(
        JointKind::Hinge { limits: Some([Radians::new(-0.05), Radians::new(0.05)]) },
        DVec3::ZERO,
        DVec3::ZERO,
        DVec3::Z,
    );
    let pivot = DVec3::new(SEAT, 0.93, 0.0);
    (bearings.anchor_parent, bearings.anchor_child) =
        (tug.1.inverse().transform_point(pivot), plate.1.inverse().transform_point(pivot));
    (bearings.frame_parent, bearings.frame_child) =
        (tug.1.rotation.conjugate() * bearings.frame_parent, plate.1.rotation.conjugate() * bearings.frame_child);
    lab.world.add_joint(tug.0, plate.0, &bearings).ok()?;
    let mut rear = [None; 2];
    for (z, slot) in [-0.7, 0.7].into_iter().zip(&mut rear) {
        wheel(lab, tug, base, DVec3::new(1.4, WHEEL.0, z))?;
        *slot = Some(wheel(lab, tug, base, DVec3::new(SEAT, WHEEL.0, z))?);
    }
    let driven = [rear[0]?, rear[1]?];

    // The trailer, its kingpin over `at`: a deck, a bogie and two legs on slides.
    let eye = Eye { centre: DVec3::new(0.0, PIN, 0.0), axis: DVec3::Y, ahead: DVec3::X, radius: Meters::new(NECK) };
    let slide = Material { friction: 0.05, ..Material::STEEL };
    let foot = |z: f64| Part::new(Shape::Sphere { radius: Meters::new(0.1) }, DVec3::new(-1.6, 0.1, z));
    let parts = [
        boxed([6.0, 0.2, 2.2], [-2.1, PIN + 0.15, 0.0], 0.15),
        (eye.pin(Meters::new(0.1)), Material::STEEL),
        boxed([0.4, 0.7, 1.0], [-4.2, 0.8, 0.0], 0.1),
        boxed([0.12, 1.0, 0.12], [-1.6, 0.65, -0.8], 0.4),
        boxed([0.12, 1.0, 0.12], [-1.6, 0.65, 0.8], 0.4),
        (foot(-0.8), slide),
        (foot(0.8), slide),
    ];
    let trailer = add(lab, &parts, at)?;
    for z in [-0.75, 0.75] {
        wheel(lab, trailer, at, DVec3::new(-4.2, WHEEL.0, z))?;
    }
    let coupling = Coupling::new(
        [plate.0, trailer.0],
        jaw.on(&plate.1),
        eye.on(&trailer.1),
        Hold::Pin,
        Grade::fifth_wheel(Newtons::new(150e3)),
    );
    lab.readouts.yards.push(Yard { coupling, driven, doing: Doing::Backing, since: 0.0 });
    Some(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tug backs on, locks, draws the trailer some metres, lets go and leaves it standing, and couples again.
    #[test]
    fn the_tug_couples_draws_and_lets_go() {
        let mut lab = Lab::new();
        yard(&mut lab, DVec3::ZERO).unwrap();
        let trailer = lab.readouts.yards[0].coupling.bodies[1];
        let start = lab.world.pose(trailer).unwrap().position.x;
        let mut locked = 0;
        let mut before = false;
        let mut time = 0.0;
        while time < 40.0 {
            lab.world.step();
            time += lab.world.settings().step.value();
            work(&mut lab);
            let now = lab.readouts.yards[0].coupling.joint().is_some();
            locked += u32::from(now && !before);
            before = now;
        }
        let went = lab.world.pose(trailer).unwrap().position.x - start;
        assert!(locked >= 2 && went > 8.0, "locked {locked} times, drawn {went} m");
        assert_eq!(lab.world.faults(), 0);
    }
}
