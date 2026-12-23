//! A steering wheel on a column that folds in a crash (`docs/catalogue/suspension-steering.md`, `steering_column`: "energy-absorbing collapse").
//!
//! The column's upper tube slides into its lower one past balls that plough grooves in it, or tears a strip, at about one force over the whole of its stroke
//! (Skeels, "The General Motors energy-absorbing steering column", SAE 670053, 1967). So whoever is thrown on the wheel is slowed by that force and no more
//! until the stroke is used up. FMVSS 203 has a 36 kg body block thrown at the wheel at 24 km/h, which it must not meet with more than 11.12 kN. A column
//! of the years before that was a solid shaft.
//!
//! In the world it is a slider with dry friction along the column, its wheel a body of its own: it stays where it was driven to.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointFriction, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Shape,
    World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, NewtonMeters, Newtons};

use crate::rig::SpawnError;

/// The wheel with its boss: its thickness along the column and its size across, m, and its mass, kg.
const WHEEL: (f64, f64, f64) = (0.05, 0.38, 3.5);

/// What a column folds at.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ColumnSpec {
    /// The force it folds at, along it.
    pub holds: Newtons,
    /// How far it folds.
    pub stroke: Meters,
}

impl ColumnSpec {
    /// A car's (estimates of the class: FMVSS 203's block is stopped in it, and its wheel ends clear of the dash).
    pub const CAR: Self = Self { holds: Newtons::new(6_000.0), stroke: Meters::new(0.15) };
}

/// A steering wheel on its column.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Column {
    /// The wheel's body, its own `x` down the column.
    pub wheel: BodyId,
    joint: JointId,
}

impl Column {
    /// A wheel with its middle at `hub` on a column that runs `down` from it, both world, in `cab`, moving with it. A column with no `folds` is a solid shaft.
    ///
    /// # Errors
    ///
    /// A body or a joint that the world refuses.
    pub fn new(
        world: &mut World,
        cab: BodyId,
        (hub, down): (DVec3, DVec3),
        folds: Option<ColumnSpec>,
    ) -> Result<Self, SpawnError> {
        let (thick, wide, mass) = WHEEL;
        let down = down.normalize_or(DVec3::X);
        let turn = DQuat::from_rotation_arc(DVec3::X, down);
        let size = DVec3::new(thick, wide, wide);
        let i = |a: f64, b: f64| KilogramMetersSquared::new(mass * (a * a + b * b) / 12.0);
        let own = MassProperties {
            mass: Kilograms::new(mass),
            inertia: [i(wide, wide), i(thick, wide), i(thick, wide)],
            volume: CubicMeters::new(size.x * size.y * size.z),
        };
        let trim = Material { friction: 0.5, ..Material::RUBBER };
        let mut desc = BodyDesc::dynamic(Shape::cuboid(size), trim, Pose::new(hub, turn)).with_mass(own);
        let (pose, (v, _)) = world.pose(cab).zip(world.velocity(cab)).ok_or(SpawnError::Body)?;
        desc.velocity = v;
        let wheel = world.add_body(&desc).map_err(|_| SpawnError::Body)?;
        let kind = match folds {
            Some(s) => JointKind::Slider { limits: Some([Meters::new(-1e-3), s.stroke]) },
            None => JointKind::Fixed,
        };
        let mut desc = JointDesc::new(kind, pose.inverse().transform_point(hub), DVec3::ZERO, DVec3::X);
        desc.frame_parent = pose.rotation.inverse() * turn;
        let joint = world.add_joint(cab, wheel, &desc).map_err(|_| SpawnError::Joint)?;
        if let Some(s) = folds {
            world.set_joint_friction(joint, JointFriction { torque: NewtonMeters::new(0.0), force: s.holds });
        }
        Ok(Self { wheel, joint })
    }

    /// How far it has folded.
    #[must_use]
    pub fn folded(&self, world: &World) -> Meters {
        match world.joint_motion(self.joint) {
            Some(JointMotion::Sliding { travel, .. }) => travel,
            _ => Meters::new(0.0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_physics::Settings;
    use kn_units::Seconds;

    /// FMVSS 203's block, 36 kg at 24 km/h: its 800 J fold a column of 6 kN by 0.133 m, less what the wheel's own 3.5 kg take of the blow, 0.121 m, and it is
    /// met with those 6 kN where the rule allows 11.12. A solid shaft stops it at once, with many times that. The world's own
    /// steps of 1/240 s, in one of which it goes 28 mm, fold it a third less.
    #[test]
    fn a_body_block_folds_it() {
        let run = |folds, rate: u32| {
            let mut world = World::new(Settings { step: Seconds::new(1.0 / f64::from(rate)), ..Settings::default() });
            let cab = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::X * 2.0));
            let cab = world.add_body(&cab).unwrap();
            let column = Column::new(&mut world, cab, (DVec3::X, DVec3::X), folds).unwrap();
            let own = MassProperties {
                mass: Kilograms::new(36.0),
                inertia: [1.0, 2.0, 2.0].map(KilogramMetersSquared::new),
                volume: CubicMeters::new(0.03),
            };
            let shape = Shape::cuboid(DVec3::new(0.2, 0.3, 0.3));
            let mut block = BodyDesc::dynamic(shape, Material::RUBBER, Pose::at(DVec3::X * 0.8)).with_mass(own);
            block.velocity = DVec3::X * (24.0 / 3.6);
            let block = world.add_body(&block).unwrap();
            let (mut was, mut worst) = (24.0 / 3.6, 0.0_f64);
            for _ in 0..rate / 4 {
                world.step();
                let now = world.velocity(block).unwrap().0.x;
                worst = worst.max(36.0 * (was - now) * f64::from(rate));
                was = now;
            }
            (column.folded(&world).value(), worst)
        };
        let (fine, coarse, solid) = (run(Some(ColumnSpec::CAR), 1920), run(Some(ColumnSpec::CAR), 240), run(None, 240));
        println!("{fine:.3?}, at 240 Hz {coarse:.3?}, solid {solid:.3?}");
        assert!((fine.0 / 0.121 - 1.0).abs() < 0.08, "{fine:?}");
        // A step of 240 Hz is 4 ms: the rule leaves out what lasts less than 3.
        assert!(coarse.1 < 11_120.0 && solid.1 > 2.0 * 11_120.0, "{coarse:?} {solid:?}");
    }
}
