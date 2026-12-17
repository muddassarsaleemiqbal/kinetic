//! A test bench: shafts as leaf hinges on one fixed housing, in no gravity, each a body of a given inertia about its
//! axis spinning on its own (`machines-drivetrain.md` §1.1), and a driveline on them.

use kn_drivetrain::{Driveline, Shaft};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose};
use kn_physics::{Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters};

use crate::DrivelineLink;

/// A bench.
pub struct Rig {
    pub world: World,
    pub line: Driveline,
    pub link: Option<DrivelineLink>,
    joints: Vec<JointId>,
    housing: BodyId,
}

impl Rig {
    /// An empty bench at 240 Hz.
    pub fn new() -> Self {
        Self::at(1.0 / 240.0)
    }

    /// An empty bench stepping `step` seconds.
    pub fn at(step: f64) -> Self {
        let settings = Settings { gravity: DVec3::ZERO, step: kn_units::Seconds::new(step), ..Settings::default() };
        let mut world = World::new(settings);
        let housing = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::ZERO));
        let housing = world.add_body(&housing).unwrap();
        Self { world, line: Driveline::new(), link: None, joints: Vec::new(), housing }
    }

    /// A shaft of `inertia` kg·m² about its axis, turning at `rate` rad/s.
    pub fn shaft(&mut self, inertia: f64, rate: f64) -> Shaft {
        self.hinged(inertia, rate, None)
    }

    /// A shaft at rest whose hinge stops it at `limits`, rad (`docs/decisions.md` §207).
    pub fn stopped_shaft(&mut self, inertia: f64, limits: [f64; 2]) -> Shaft {
        self.hinged(inertia, 0.0, Some(limits.map(kn_units::Radians::new)))
    }

    /// The moment the hinge of shaft `s` holds about its axis, N·m.
    pub fn held(&self, s: Shaft) -> f64 {
        self.world.joint_load(self.joints[s.index()]).unwrap().moment.x
    }

    fn hinged(&mut self, inertia: f64, rate: f64, limits: Option<[kn_units::Radians; 2]>) -> Shaft {
        let k = f64::from(u32::try_from(self.joints.len()).unwrap());
        let at = DVec3::new(0.0, 2.0 + k, 0.0);
        let mass = MassProperties {
            mass: Kilograms::new(1.0),
            inertia: [inertia, 0.5 * inertia + 0.01, 0.5 * inertia + 0.01].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(1e-3),
        };
        let shape = Shape::Sphere { radius: Meters::new(0.05) };
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at)).with_mass(mass);
        desc.angular_velocity = DVec3::X * rate;
        let body = self.world.add_body(&desc).unwrap();
        let mut joint = JointDesc::new(JointKind::Hinge { limits }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        joint.anchor_parent = at;
        let j = self.world.add_joint(self.housing, body, &joint).unwrap();
        self.joints.push(j);
        self.line.shaft()
    }

    /// Links the driveline, or syncs rows made since.
    pub fn link(&mut self) {
        match &mut self.link {
            Some(l) => l.sync(&mut self.world, &mut self.line).unwrap(),
            None => self.link = Some(DrivelineLink::new(&mut self.world, &mut self.line, &self.joints).unwrap()),
        }
    }

    /// One step.
    pub fn step(&mut self) {
        if self.link.is_none() {
            self.link();
        }
        if let Some(l) = &mut self.link {
            l.step(&mut self.world, &mut self.line);
        }
    }

    /// The step, s.
    pub fn h(&self) -> f64 {
        self.world.settings().step.value()
    }

    /// A shaft's rate.
    pub fn rate(&self, s: Shaft) -> f64 {
        match self.world.joint_motion(self.joints[s.index()]) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => panic!("not a hinge"),
        }
    }

    /// A shaft's angle.
    #[allow(dead_code, reason = "used by later cases")]
    pub fn angle(&self, s: Shaft) -> f64 {
        match self.world.joint_motion(self.joints[s.index()]) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => panic!("not a hinge"),
        }
    }

    /// The world's substeps over the last step (1 unless a shaft split it).
    pub fn substeps(&self) -> usize {
        self.world.substeps_last()
    }
}
