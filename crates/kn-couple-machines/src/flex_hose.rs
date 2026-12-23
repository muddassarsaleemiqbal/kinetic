//! A hose that is a body of the world: pieces on ball joints that bend as its wall does, and what leaves its open end pushing it about.
//!
//! What a jet pushes back with goes along the end it leaves, wherever that points. A hose bends under so little that such a push does not hold it out: past `20.05 E I / L²` (Beck, "Die Knicklast des einseitig
//! eingespannten, tangential gedrückten Stabes", *ZAMP* 3, 1952) any bend feeds on it, and the end whips until its own drag, the ground or whoever is in the way takes out what the jet puts in. What wears a bend away
//! inside the wall brings that down to about a half (Ziegler's paradox).

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, JointDesc, JointId, JointKind, MassProperties, Material, Pose, Shape, World,
};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian,
    Newtons, Seconds,
};

/// What a hose is made of.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FlexHoseSpec {
    /// How thick it is outside.
    pub outside: Meters,
    /// What a metre of it weighs with what is in it.
    pub mass: KilogramsPerMeter,
    /// What it bends with, `E I`, N·m².
    pub stiff: f64,
    /// How long a bend takes to wear away inside its wall: its damping over its stiffness.
    pub slack: Seconds,
    /// What its end's coupling weighs.
    pub end: Kilograms,
}

impl FlexHoseSpec {
    /// A contractor's 19 mm air hose, two plies of cord in rubber, 30 mm outside: 0.55 kg/m, a claw coupling of 0.45 kg on its end. It lies in a ring of some 0.25 m under its own hand's pull, so it bends with
    /// some 1.5 N·m² (**estimate**).
    #[must_use]
    pub const fn air() -> Self {
        Self {
            outside: Meters::new(0.030),
            mass: KilogramsPerMeter::new(0.55),
            stiff: 1.5,
            slack: Seconds::new(0.004),
            end: Kilograms::new(0.45),
        }
    }
}

/// A hose laid out in the world.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FlexHose {
    pieces: Vec<BodyId>,
    joints: Vec<JointId>,
    /// Half a piece's length, m.
    half: f64,
}

impl FlexHose {
    /// Lays one from `at`, a point of `from`, along `way` (both the world's) in `count` pieces over `length`, its start held as straight as `way`. `None` if the world will not take it.
    #[must_use]
    pub fn lay(
        world: &mut World,
        spec: &FlexHoseSpec,
        (from, at, way): (BodyId, DVec3, DVec3),
        (length, count): (Meters, u32),
    ) -> Option<Self> {
        let long = length.value() / f64::from(count.max(1));
        let (half, radius) = (0.5 * long, 0.5 * spec.outside.value());
        let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::X));
        let base = world.pose(from)?;
        let shape = Shape::Capsule { half_length: Meters::new(half - 0.5 * radius), radius: Meters::new(radius) };
        let rate = NewtonMetersPerRadian::new(spec.stiff / long);
        let compliance = Compliance {
            angular_stiffness: rate,
            angular_damping: NewtonMeterSecondsPerRadian::new(rate.value() * spec.slack.value()),
            ..Compliance::default()
        };
        let mut out = Self { pieces: Vec::new(), joints: Vec::new(), half };
        let mut before = None;
        for k in 0..count.max(1) {
            let mass = spec.mass.value() * long + if k + 1 == count { spec.end.value() } else { 0.0 };
            let across = mass * (long * long / 12.0 + radius * radius / 4.0);
            let about = 0.8 * mass * radius * radius;
            let props = MassProperties {
                mass: Kilograms::new(mass),
                inertia: [about, across, across].map(KilogramMetersSquared::new),
                volume: shape.volume(),
            };
            let pose = Pose::new(at + turn * DVec3::X * (long * (f64::from(k) + 0.5)), turn);
            let body = world.add_body(&BodyDesc::dynamic(shape, Material::RUBBER, pose).with_mass(props)).ok()?;
            let (parent, anchor, frame) = match before {
                Some(b) => (b, DVec3::X * half, DQuat::IDENTITY),
                None => (from, base.inverse().transform_point(at), base.rotation.inverse() * turn),
            };
            let desc = JointDesc {
                frame_parent: frame,
                ..JointDesc::new(JointKind::Ball, anchor, -DVec3::X * half, DVec3::X)
            };
            out.joints.push(world.add_joint(parent, body, &desc.with_compliance(compliance)).ok()?);
            out.pieces.push(body);
            before = Some(body);
        }
        Some(out)
    }

    /// Its pieces from its start.
    #[must_use]
    pub fn pieces(&self) -> &[BodyId] {
        &self.pieces
    }

    /// Its last piece, and where on that its mouth is.
    #[must_use]
    pub fn end(&self) -> Option<(BodyId, DVec3)> {
        Some((*self.pieces.last()?, DVec3::X * self.half))
    }

    /// Where its mouth is, which way it points and how fast it goes.
    #[must_use]
    pub fn mouth(&self, world: &World) -> Option<(DVec3, DVec3, DVec3)> {
        let (body, tip) = self.end()?;
        let (pose, (v, spin)) = (world.pose(body)?, world.velocity(body)?);
        let at = pose.transform_point(tip);
        Some((at, pose.rotation * DVec3::X, v + spin.cross(at - pose.position)))
    }

    /// Pushes its mouth back along itself with `push`, over the coming step.
    pub fn recoil(&self, world: &mut World, push: Newtons) {
        let (Some((body, _)), Some((at, way, _))) = (self.end(), self.mouth(world)) else { return };
        if push.value() > 0.0 {
            world.wake(body);
            world.apply_force(body, way * -push.value(), at);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_physics::Settings;

    /// Held at one end and pushed at its other along itself, a hose of 2 m is left alone by half of Beck's `20.05 E I / L²`, less what its own damping takes off that, and thrown about by a quarter more than all of it.
    #[test]
    fn a_push_along_its_end_throws_it_about_past_becks_load() {
        let spec = FlexHoseSpec { end: Kilograms::ZERO, slack: Seconds::new(1e-5), ..FlexHoseSpec::air() };
        let swings = |share: f64| {
            let step = Seconds::new(1.0 / 960.0);
            let mut world = World::new(Settings { gravity: DVec3::ZERO, step, ..Settings::default() });
            let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY);
            let post = world.add_body(&post).unwrap();
            let hose =
                FlexHose::lay(&mut world, &spec, (post, DVec3::X * 0.1, DVec3::X), (Meters::new(2.0), 16)).unwrap();
            let push = share * 20.05 * spec.stiff / 4.0;
            let (mut early, mut late) = (0.0_f64, 0.0_f64);
            for k in 0..12 * 960 {
                if k < 48 {
                    let (body, tip) = hose.end().unwrap();
                    let at = world.pose(body).unwrap().transform_point(tip);
                    world.apply_force(body, DVec3::Y * 0.05, at);
                }
                hose.recoil(&mut world, Newtons::new(push));
                world.step();
                let off = hose.mouth(&world).unwrap().0.y.abs();
                if k < 3 * 960 {
                    early = early.max(off)
                } else if k > 9 * 960 {
                    late = late.max(off)
                }
            }
            println!("{share} of it, {push:.1} N: {:.1} mm, then {:.1}", 1e3 * early, 1e3 * late);
            (early, late)
        };
        let (calm, wild) = (swings(0.45), swings(1.25));
        assert!(calm.1 < 1.05 * calm.0 && calm.0 < 0.1 && wild.1 > 0.4);
    }
}
