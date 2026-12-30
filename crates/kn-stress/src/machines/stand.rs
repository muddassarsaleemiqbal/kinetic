//! A test stand for drivelines: shafts as leaf hinges on one fixed housing, in no gravity, each a body of a given
//! inertia about its axis (`machines-drivetrain.md` §1.1), and a driveline on them through `DrivelineLink`
//! (`kn-couple-machines`' own test bench, as content for the benches and scenes).

use kn_couple::Line;
use kn_couple_lod::Domain;
use kn_couple_machines::DrivelineLink;
use kn_drivetrain::{Driveline, Shaft};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Burden, ContactLayers, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose,
};
use kn_physics::{Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, Seconds};

use crate::Coupled;
use crate::save::part;

/// A driveline as a domain of the step driver's, beside the networks on the same shafts.
struct Shafts<'a> {
    line: &'a mut Driveline,
    link: &'a mut DrivelineLink,
    step: f64,
}

impl Domain for Shafts<'_> {
    fn ports(&self) -> usize {
        self.line.shafts()
    }

    fn drives_awake(&self, world: &World) -> bool {
        self.link.lines(self.line).all(|(j, ..)| world.drive_awake(j))
    }

    fn prepare(&mut self, world: &mut World) {
        let _ = self.link.sync(world, self.line);
    }

    fn sense(&mut self, world: &World) {
        self.link.sense(world);
    }

    fn solve(&mut self, dt: f64) {
        self.link.solve(self.line, dt);
    }

    fn drive(&self, lines: &mut Vec<Line>) {
        for (joint, effort, damping) in self.link.lines(self.line) {
            kn_couple::add(lines, Line { joint, rotary: true, effort, damping });
        }
    }

    fn couple(&mut self, world: &mut World, _: &mut [Line]) {
        self.link.set_rows(world, self.line);
    }

    fn settle(&mut self, world: &World, _: f64) {
        self.link.observe(world, self.line);
    }

    fn commit(&mut self) {
        self.link.settle(self.line, self.step);
    }
}

/// A stand.
pub struct Stand {
    /// The world the shafts turn in.
    pub world: World,
    /// The driveline on them.
    pub line: Driveline,
    link: Option<DrivelineLink>,
    joints: Vec<JointId>,
    bodies: Vec<BodyId>,
    housing: BodyId,
    /// How many of its shafts stand in bays of their own.
    apart: usize,
}

/// A driveline of its own in a stand's world, beside others ([`Stand::apart`]): only [`Self::put`] writes to the world, or in a notebook over it, so the
/// parts of many work side by side.
#[derive(Default)]
pub struct Bay {
    /// The driveline.
    pub line: Driveline,
    link: DrivelineLink,
    /// Its shafts' bodies.
    bodies: Vec<BodyId>,
}

impl Bay {
    /// A shaft's angle and rate as the last step left them.
    #[must_use]
    pub fn motion(&self, shaft: Shaft) -> (f64, f64) {
        self.link.motion(shaft)
    }

    /// Has it stepped once in `every` steps of the world's, those that `phase` picks ([`World::set_pace`]).
    pub fn pace(&self, world: &mut World, every: u32, phase: u32) {
        world.set_pace(&self.bodies, every, phase);
    }

    /// How many of the world's steps the coming one stands for, for it: 0 where it sits it out.
    #[must_use]
    pub fn due(&self, world: &World) -> u32 {
        self.bodies.first().map_or(1, |&b| world.due(b))
    }

    /// Its parts work out the coming step of `dt` seconds.
    pub fn solve(&mut self, dt: f64) {
        self.link.solve(&mut self.line, dt);
    }

    /// Sets what they found in the world, or notes it down.
    pub fn put(&mut self, world: &mut impl Burden) {
        self.link.put(world, &mut self.line);
    }

    /// After the world's step: its parts read what was solved.
    pub fn after(&mut self, world: &World) {
        self.link.after(world, &mut self.line);
    }

    /// Its save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let line = self.line.save().map_err(|e| format!("saving a bay's driveline: {e}"))?;
        part::write(&(line, &self.link), "a bay")
    }

    /// Reads [`Self::save`]'s bytes back into a bay with the same shafts and parts.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (line, link): (Vec<u8>, DrivelineLink) = part::read(bytes, "a bay")?;
        self.line.load(&line).map_err(|e| format!("reading a bay's driveline: {e}"))?;
        self.link = link;
        Ok(())
    }
}

impl Stand {
    /// An empty stand stepping `step` seconds. `None` if the world will not take its housing.
    #[must_use]
    pub fn new(step: f64) -> Option<Self> {
        let settings = Settings { gravity: DVec3::ZERO, step: Seconds::new(step), ..Settings::default() };
        let mut world = World::new(settings);
        let housing = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::ZERO));
        let housing = world.add_body(&housing).ok()?;
        Some(Self {
            world,
            line: Driveline::new(),
            link: None,
            joints: Vec::new(),
            bodies: Vec::new(),
            housing,
            apart: 0,
        })
    }

    /// A shaft of `inertia` kg·m² about its axis, turning at `rate` rad/s. `None` if the world will not take it.
    pub fn shaft(&mut self, inertia: f64, rate: f64) -> Option<Shaft> {
        let k = f64::from(u32::try_from(self.apart + self.joints.len()).unwrap_or(u32::MAX));
        let at = DVec3::new(0.0, 2.0 + k, 0.0);
        let mass = MassProperties {
            mass: Kilograms::new(1.0),
            inertia: [inertia, 0.5 * inertia + 0.01, 0.5 * inertia + 0.01].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(1e-3),
        };
        let shape = Shape::Sphere { radius: Meters::new(0.05) };
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at)).with_mass(mass);
        desc.angular_velocity = DVec3::X * rate;
        let body = self.world.add_body(&desc).ok()?;
        self.world.set_contact_layers(body, ContactLayers::NONE);
        let mut joint = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        joint.anchor_parent = at;
        let j = self.world.add_joint(self.housing, body, &joint).ok()?;
        self.joints.push(j);
        self.bodies.push(body);
        Some(self.line.shaft())
    }

    /// Takes the driveline made so far off the stand, its shafts and rows in the stand's world still, and leaves the stand an empty one
    /// for the next. `None` if the world refuses a row of it.
    pub fn apart(&mut self) -> Option<Bay> {
        let mut line = core::mem::take(&mut self.line);
        let joints = core::mem::take(&mut self.joints);
        self.apart += joints.len();
        let mut link = DrivelineLink::new(&mut self.world, &mut line, &joints).ok()?;
        link.sense(&self.world);
        Some(Bay { line, link, bodies: core::mem::take(&mut self.bodies) })
    }

    /// One step: links the driveline first if it is not yet, or syncs rows made since.
    pub fn step(&mut self) {
        if self.link.is_none() {
            self.link = DrivelineLink::new(&mut self.world, &mut self.line, &self.joints).ok();
        }
        if let Some(l) = &mut self.link {
            l.step(&mut self.world, &mut self.line);
        }
    }

    /// One step with `nets` on its shafts too (an oil pump on an engine's crank): the step driver's order
    /// (`kn_couple_lod::step`), the driveline one more domain on the same hinges.
    pub fn step_with(&mut self, nets: &mut [Coupled<f64>]) {
        if self.link.is_none() {
            self.link = DrivelineLink::new(&mut self.world, &mut self.line, &self.joints).ok();
        }
        let dt = self.world.settings().step.value();
        let Some(link) = &mut self.link else { return };
        let mut shafts = [Shafts { line: &mut self.line, link, step: dt }];
        kn_couple_lod::step(&mut self.world, (nets, &mut shafts), &mut Vec::new(), dt);
    }

    /// A shaft's hinge.
    #[must_use]
    pub fn joint(&self, s: Shaft) -> Option<JointId> {
        self.joints.get(s.index()).copied()
    }

    /// A shaft's angle and rate.
    #[must_use]
    pub fn motion(&self, s: Shaft) -> (f64, f64) {
        match self.joints.get(s.index()).and_then(|&j| self.world.joint_motion(j)) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// Its save: its world's, its driveline's and their link.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the stand's world: {e}"))?;
        let line = self.line.save().map_err(|e| format!("saving the stand's driveline: {e}"))?;
        part::write(&(world, line, &self.link), "the stand")
    }

    /// Reads [`Self::save`]'s bytes back into a stand with the same shafts and parts.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, line, link): (Vec<u8>, Vec<u8>, Option<DrivelineLink>) = part::read(bytes, "the stand")?;
        self.world = World::restore(&world).map_err(|e| format!("reading the stand's world: {e}"))?;
        self.line.load(&line).map_err(|e| format!("reading the stand's driveline: {e}"))?;
        self.link = link;
        Ok(())
    }
}
