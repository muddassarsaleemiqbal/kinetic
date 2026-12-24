//! A four-wheel-drive car on double wishbones, every link a body: at each corner a lower and an upper arm hinged to the
//! frame, a knuckle on a ball joint at each arm's end, a rod that holds its toe, a coil-over strut from the frame to
//! the lower arm, and a wheel on a tyre: 29 bodies, 36 joints, twelve of them closing loops. One that is to be
//! [steered](Car::steered) has its front rods on a rack that slides across the frame.
//!
//! Its sizes are a mid-size pickup's (Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992, chapter 5: ride rates
//! of 1 to 1.5 Hz, dampers of 0.2 to 0.4 of critical), estimates for a vehicle of its kind.

use kn_couple_traction::{ASPHALT_MODULUS, ASPHALT_POISSON, Life, Road, RoadPoint, Tyre};
use kn_lod_mech::{ReduceError, ReducedTree, Vehicle, Wheel};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, Drive, JointId, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_tyre::brush::Savkoor;
use kn_tyre::patch::rolling_radius;
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    Joules, Kelvin, KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters,
    NewtonSecondsPerMeter, Newtons, NewtonsPerMeter, Pascals,
};

use crate::rig::{Rig, along, cuboid, cylinder};
use crate::save::part;

/// Its axles before and behind its centre, its wheels to each side, and the frame's centre over the hubs, m.
const HALF_BASE: f64 = 1.5;
const HALF_TRACK: f64 = 0.8;
const OVER_HUBS: f64 = 0.3;
/// Its frame's mass with all it carries, kg, and its inertia about its own axes, kg·m².
const FRAME: f64 = 1_640.0;
const INERTIA: [f64; 3] = [560.0, 2_700.0, 2_450.0];
/// A strut's spring, N/m, how far it is pressed where the car is built, m, and its stroke either way of there.
const SPRING: f64 = 82_000.0;
const PRESSED: f64 = 0.078;
const STROKE: f64 = 0.07;
/// The tyre, and a wheel's mass, kg.
pub(super) const TYRE: &str = "265/70R16";
const WHEEL: f64 = 28.0;
/// The steering rack's mass, kg, its stroke either way, m, and how stiffly its box holds it, N/m and N·s/m (estimates).
const RACK: (f64, f64, f64, f64) = (6.0, 0.075, 4.0e5, 4.0e3);

#[cfg(test)]
pub(super) mod tests;

/// `n` as a float.
fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// A car and the world it is in.
pub struct Car {
    /// Its world.
    pub world: World,
    /// Its frame.
    pub frame: BodyId,
    /// Its suspension's hubs and frame, as its reduced tree is made from.
    pub vehicle: Vehicle,
    tyres: Vec<Tyre>,
    /// The reduced tree that stands in for its suspension, once it has been worked out.
    tree: Option<ReducedTree>,
    /// Its steering rack's slide, if it is steered.
    rack: Option<JointId>,
}

impl Car {
    /// The car on its wheels over the origin of a flat road, heading along `+x` at `speed`, its struts' dampers at
    /// `damping` N·s/m. `None` if it cannot be built.
    #[must_use]
    pub fn new(speed: f64, damping: f64) -> Option<Self> {
        Self::built(speed, damping, false)
    }

    /// The same with a rack to steer its front wheels by ([`Car::steer`]).
    #[must_use]
    pub fn steered(speed: f64, damping: f64) -> Option<Self> {
        Self::built(speed, damping, true)
    }

    fn built(speed: f64, damping: f64, steers: bool) -> Option<Self> {
        let mut world = World::new(Settings::default());
        let size = Generated::from(&Designation::parse(TYRE)?, None)?;
        let hubs = size.free.value() - 0.02;
        let mut rig = Rig::new(&mut world, 1);
        let at = DVec3::new(0.0, hubs + OVER_HUBS, 0.0);
        let shape = cuboid(3.6, 0.3, 0.7);
        let mass = MassProperties {
            mass: Kilograms::new(FRAME),
            inertia: INERTIA.map(KilogramMetersSquared::new),
            volume: shape.volume(),
        };
        let going = Going { speed, spin: speed / hubs };
        let frame = going.part(&mut rig, shape, Pose::new(at, DQuat::IDENTITY), Some(mass))?;
        let rack = if steers { Some(rack(&mut rig, &going, frame, hubs)?) } else { None };
        let (mut wheels, mut joints) = (Vec::new(), Vec::new());
        for (x, side) in [(HALF_BASE, -1.0), (HALF_BASE, 1.0), (-HALF_BASE, -1.0), (-HALF_BASE, 1.0)] {
            let rods = rack.filter(|_| x > 0.0).map_or(frame, |(body, _)| body);
            let middle = (DVec3::new(x, hubs, 0.0), side);
            let (wheel, hub) = corner(&mut rig, (frame, rods), middle, &going, (size.free.value(), damping))?;
            wheels.push(wheel);
            joints.push(hub);
        }
        let mut tyres = Vec::new();
        for (&wheel, &hub) in wheels.iter().zip(&joints) {
            tyres.push(Tyre::new(&mut world, (wheel, hub), DVec3::X, size, size.placard).ok()?);
        }
        let rim = size.rim / 2.0;
        let radius = rolling_radius(size.free, Meters::new(0.02), rim, size.construction);
        let turning = joints.iter().map(|&hub| Wheel { hub, radius }).collect();
        let held = rack.iter().map(|&(_, slide)| slide).collect();
        // Its twelve loops are the machine solver's work (docs/decisions.md §1318).
        world.set_machine_solver(true);
        let vehicle = Vehicle { frame, wheels: turning, held };
        Some(Self { world, frame, vehicle, tyres, tree: None, rack: rack.map(|(_, slide)| slide) })
    }

    /// Slides its rack to `share` of its stroke, 1 all the way to turn left; nothing where it has none.
    pub(crate) fn steer(&mut self, share: f64) {
        let Some(rack) = self.rack else { return };
        let (_, stroke, stiffness, _) = RACK;
        let force = Newtons::new(stiffness * stroke * share.clamp(-1.0, 1.0));
        self.world.set_joint_drive(rack, Drive::Force { force, damping: NewtonSecondsPerMeter::new(0.0) });
    }

    /// Its tyres: front left, front right, rear left, rear right.
    pub(crate) fn tyres(&self) -> &[Tyre] {
        &self.tyres
    }

    /// One step on `road`, `torque` N·m driving each wheel ahead, or its brake pressed for that much where it is
    /// negative: a brake slows a wheel and then holds it. False where a tyre's row could not be set.
    pub fn step(&mut self, road: &impl Road, torque: f64) -> bool {
        for &Wheel { hub, .. } in &self.vehicle.wheels {
            let drive = Drive::Torque {
                torque: NewtonMeters::new(-torque.max(0.0)),
                damping: NewtonMeterSecondsPerRadian::new(0.0),
            };
            self.world.set_joint_drive(hub, drive);
        }
        self.brakes(torque);
        self.go(road)
    }

    /// Gives each of its tyres air, heat and a tread of its own at the day's 20 °C, less its share of the `slid` work a
    /// far vehicle's treads have done.
    pub fn wear(&mut self, slid: Joules) {
        let warm = Kelvin::STANDARD_AMBIENT;
        let each = slid / count(self.tyres.len().max(1));
        for t in &mut self.tyres {
            let size = *t.size();
            let life = Life::new(&size, size.placard, warm);
            let tread = *life.tread();
            let life = life.with_tread(tread.worn(tread.loss(each, 1.0, 1.0, (size.tread, size.free))));
            t.live(life);
        }
    }

    /// The mean depth of its treads, once they wear ([`Car::wear`]).
    #[must_use]
    pub fn tread(&self) -> Option<Meters> {
        let depths: Option<Vec<f64>> = self.tyres.iter().map(|t| Some(t.life()?.tread().depth.value())).collect();
        let depths = depths.filter(|d| !d.is_empty())?;
        Some(Meters::new(depths.iter().sum::<f64>() / count(depths.len())))
    }

    /// Its brakes pressed for what of `torque` N·m a wheel is negative.
    pub(crate) fn brakes(&mut self, torque: f64) {
        for t in &mut self.tyres {
            t.set_brake(NewtonMeters::new((-torque).max(0.0)));
        }
    }

    /// One step on `road` with its wheels driven as they are. False where a tyre's row could not be set.
    pub(crate) fn go(&mut self, road: &impl Road) -> bool {
        if let Some(r) = self.tree.as_mut().filter(|t| t.is_reduced()) {
            r.drive(&mut self.world);
        }
        let mut fine = true;
        for t in &mut self.tyres {
            fine &= t.prepare(&mut self.world, road);
        }
        self.world.step();
        for t in &mut self.tyres {
            t.finish(&self.world);
        }
        fine
    }

    /// Works out the reduced tree that can stand in for its suspension, from it as it stands: what [`Car::reduce`]
    /// otherwise does the first time it is asked, most of its work.
    ///
    /// # Errors
    ///
    /// [`ReduceError`]; it stays as it was.
    pub(super) fn compile(&mut self) -> Result<(), ReduceError> {
        if self.tree.is_none() {
            self.tree = Some(ReducedTree::of(&self.world, &self.vehicle)?);
        }
        Ok(())
    }

    /// Swaps its suspension for its reduced tree. Returns the kinetic energy the parts had of their own.
    ///
    /// # Errors
    ///
    /// [`ReduceError`]; it stays as it was.
    pub fn reduce(&mut self) -> Result<Joules, ReduceError> {
        self.compile()?;
        let lost = self.tree.as_mut().ok_or(ReduceError::Not)?.reduce(&mut self.world)?;
        // A body on four slides has no loop: the world's own solver, which its slides were fitted on, is as quick.
        self.world.set_machine_solver(false);
        Ok(lost)
    }

    /// Puts its suspension back. Returns the kinetic energy that took.
    ///
    /// # Errors
    ///
    /// [`ReduceError`]; it stays reduced.
    pub fn restore(&mut self) -> Result<Joules, ReduceError> {
        let lost = self.tree.as_mut().ok_or(ReduceError::Not)?.restore(&mut self.world)?;
        self.world.set_machine_solver(true);
        Ok(lost)
    }

    /// It as bytes: its world, its tyres and its reduced tree, in use or not.
    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving a car: {e}"))?;
        part::write(&(world, &self.tyres, &self.tree), "a car")
    }

    /// Reads [`Car::save`]'s bytes over this one, another of the same.
    pub(super) fn read_back(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, tyres, tree): (Vec<u8>, _, _) = part::read(bytes, "a car")?;
        self.world = World::restore(&world).map_err(|e| format!("reading a car: {e}"))?;
        (self.tyres, self.tree) = (tyres, tree);
        Ok(())
    }

    /// This car in `world`, a copy of its own.
    #[must_use]
    pub(super) fn over(&self, world: World) -> Self {
        let (vehicle, tyres, tree) = (self.vehicle.clone(), self.tyres.clone(), self.tree.clone());
        Self { world, frame: self.frame, vehicle, tyres, tree, rack: self.rack }
    }

    /// Its whole mass, kg, and its wheels' inertia about their axles, all of them, kg·m².
    pub(super) fn masses(&self) -> (f64, f64) {
        let model = self.world.export();
        let wheels = self.wheels();
        let turning = |b: &BodyId| model.bodies.get(b.index()).map_or(0.0, |w| w.inertia.x);
        (model.bodies.iter().map(|b| b.mass).sum(), wheels.iter().map(turning).sum())
    }

    /// Its frame's place and velocity, and its spin.
    #[must_use]
    pub fn motion(&self) -> (Pose, DVec3, DVec3) {
        let pose = self.world.pose(self.frame).unwrap_or(Pose::IDENTITY);
        let (v, w) = self.world.velocity(self.frame).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        (pose, v, w)
    }

    /// Its wheels.
    #[must_use]
    pub fn wheels(&self) -> Vec<BodyId> {
        self.tyres.iter().map(Tyre::wheel).collect()
    }

    /// The road's load on its tyres over the last step, N.
    #[must_use]
    pub fn load(&self) -> f64 {
        self.tyres.iter().map(|t| t.load().value()).sum()
    }
}

/// How the car starts: along `+x` at `speed`, m/s, its wheels turning at `spin`, rad/s.
struct Going {
    speed: f64,
    spin: f64,
}

impl Going {
    /// A steel part of the car, not turning.
    fn part(&self, rig: &mut Rig<'_>, shape: Shape, pose: Pose, mass: Option<MassProperties>) -> Option<BodyId> {
        self.body(rig, BodyDesc::dynamic(shape, Material::STEEL, pose), mass)
    }

    /// A wheel, rolling.
    fn wheel(&self, rig: &mut Rig<'_>, shape: Shape, pose: Pose, mass: MassProperties) -> Option<BodyId> {
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, pose);
        desc.angular_velocity = DVec3::NEG_Z * self.spin;
        self.body(rig, desc, Some(mass))
    }

    fn body(&self, rig: &mut Rig<'_>, mut desc: BodyDesc, mass: Option<MassProperties>) -> Option<BodyId> {
        desc.velocity = DVec3::X * self.speed;
        let desc = match mass {
            Some(m) => desc.with_mass(m),
            None => desc,
        };
        let id = rig.world.add_body(&desc).ok()?;
        rig.world.set_group(id, 1);
        Some(id)
    }
}

/// A steering rack across the frame behind its front axle, at the height its rods are aimed at: it and its slide.
fn rack(rig: &mut Rig<'_>, going: &Going, frame: BodyId, hubs: f64) -> Option<(BodyId, JointId)> {
    let (mass, stroke, stiffness, damping) = RACK;
    let at = DVec3::new(HALF_BASE - 0.14, hubs - 0.0547, 0.0);
    let shape = cylinder(0.015, 0.7);
    let steel = MassProperties {
        mass: Kilograms::new(mass),
        inertia: [0.02, 0.25, 0.25].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let bar = going.part(rig, shape, Pose::new(at, along(DVec3::Z)), Some(steel))?;
    let limits = [-stroke, stroke].map(Meters::new);
    let mut desc = rig.desc(JointKind::Slider { limits: Some(limits) }, frame, bar, at, DVec3::Z)?;
    desc.compliance = Compliance {
        linear_stiffness: NewtonsPerMeter::new(stiffness),
        linear_damping: NewtonSecondsPerMeter::new(damping),
        ..Compliance::default()
    };
    Some((bar, rig.add(frame, bar, &desc)?))
}

/// One corner under the frame, its toe rod's inner end on `rods`: its axle's middle at the hubs' height `middle`, on
/// `side` along z. Its wheel and hub.
fn corner(
    rig: &mut Rig<'_>,
    (frame, rods): (BodyId, BodyId),
    (middle, side): (DVec3, f64),
    going: &Going,
    (r, damping): (f64, f64),
) -> Option<(BodyId, JointId)> {
    let p = |x: f64, y: f64, z: f64| middle + DVec3::new(x, y, side * z);
    let between = |rig: &mut Rig<'_>, a: DVec3, b: DVec3, wide: f64| {
        let shape = cuboid((b - a).length(), 0.03, wide);
        going.part(rig, shape, Pose::new((a + b) * 0.5, along(b - a)), None)
    };
    let hinge = JointKind::Hinge { limits: None };
    let (low_in, low_out) = (p(0.0, -0.09, 0.34), p(0.0, -0.12, 0.72));
    let (high_in, high_out) = (p(0.0, 0.16, 0.42), p(0.0, 0.18, 0.68));
    let lower = between(rig, low_in, low_out, 0.12)?;
    rig.joint(hinge, frame, lower, low_in, DVec3::X)?;
    let upper = between(rig, high_in, high_out, 0.08)?;
    rig.joint(hinge, frame, upper, high_in, DVec3::X)?;
    let knuckle = going.part(rig, cuboid(0.08, 0.3, 0.08), Pose::new(p(0.0, 0.03, 0.7), DQuat::IDENTITY), None)?;
    rig.joint(JointKind::Ball, lower, knuckle, low_out, DVec3::X)?;
    rig.joint(JointKind::Ball, knuckle, upper, high_out, DVec3::X)?;
    // Aimed at the arms' instant centre and ended on the lines of their pivots, so that travel does not steer the wheel
    // (Gillespie 1992, chapter 8, "ideal steering geometry").
    let (toe_in, toe_out) = (p(-0.14, -0.0547, 0.3513), p(-0.14, -0.075, 0.714));
    let toe = between(rig, toe_in, toe_out, 0.03)?;
    rig.joint(JointKind::Ball, rods, toe, toe_in, DVec3::X)?;
    rig.joint(JointKind::Ball, toe, knuckle, toe_out, DVec3::X)?;
    strut(rig, going, (frame, lower), (p(0.0, 0.42, 0.46), p(0.0, -0.09, 0.60)), damping)?;
    let centre = p(0.0, 0.0, HALF_TRACK);
    let inertia = [WHEEL * r * r * 0.7, WHEEL * r * r * 0.4, WHEEL * r * r * 0.4].map(KilogramMetersSquared::new);
    let shape = cylinder(0.6 * r, 0.2);
    let mass = MassProperties { mass: Kilograms::new(WHEEL), inertia, volume: shape.volume() };
    let wheel = going.wheel(rig, shape, Pose::new(centre, along(DVec3::Z)), mass)?;
    Some((wheel, rig.joint(hinge, knuckle, wheel, centre, DVec3::Z)?))
}

/// A coil-over from `top` on the frame to `foot` on the lower arm: a tube and a rod sliding in it, the spring pressed
/// [`PRESSED`] where it is built.
fn strut(
    rig: &mut Rig<'_>,
    going: &Going,
    (frame, arm): (BodyId, BodyId),
    (top, foot): (DVec3, DVec3),
    damping: f64,
) -> Option<JointId> {
    let long = (foot - top).length();
    let down = (foot - top) / long;
    let tube = going.part(rig, cylinder(0.03, 0.5 * long), Pose::new(top + down * 0.25 * long, along(down)), None)?;
    let rod =
        going.part(rig, cylinder(0.012, 0.55 * long), Pose::new(foot - down * 0.275 * long, along(down)), None)?;
    rig.joint(JointKind::Ball, frame, tube, top, down)?;
    // Its travel is counted from where its spring is free, `PRESSED` longer than here.
    let limits = [-PRESSED - STROKE, -PRESSED + STROKE].map(Meters::new);
    let middle = top + down * 0.5 * long;
    let mut desc = rig.desc(JointKind::Slider { limits: Some(limits) }, tube, rod, middle, down)?;
    desc.anchor_parent += desc.frame_parent * DVec3::X * PRESSED;
    desc.compliance = Compliance {
        linear_stiffness: NewtonsPerMeter::new(SPRING),
        linear_damping: NewtonSecondsPerMeter::new(damping),
        ..Compliance::default()
    };
    let slides = rig.add(tube, rod, &desc)?;
    rig.joint(JointKind::Ball, rod, arm, foot, down)?;
    Some(slides)
}

/// A dry road across its heading: long waves, and one bump.
#[derive(Clone, Debug, Default)]
pub struct Waves {
    /// Each wave's height, m, and its length, m.
    pub waves: Vec<[f64; 2]>,
    /// Where a bump starts, how high it is and how long, m: one whole wave from trough to trough.
    pub bump: Option<[f64; 3]>,
}

impl Waves {
    /// Its height and slope at `x`.
    fn at(&self, x: f64) -> (f64, f64) {
        let turn = core::f64::consts::TAU;
        let (mut y, mut slope) = self.waves.iter().fold((0.0, 0.0), |(y, slope), &[high, long]| {
            let k = turn / long;
            (y + high * libm::sin(k * x), slope + high * k * libm::cos(k * x))
        });
        if let Some([from, high, long]) = self.bump
            && (from..from + long).contains(&x)
        {
            let k = turn / long;
            y += 0.5 * high * (1.0 - libm::cos(k * (x - from)));
            slope += 0.5 * high * k * libm::sin(k * (x - from));
        }
        (y, slope)
    }
}

impl Road for Waves {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let (y, slope) = self.at(at.x);
        Some(dry(DVec3::new(at.x, y, at.z), DVec3::new(-slope, 1.0, 0.0).normalize()))
    }
}

/// A dry asphalt road's `point`, its normal `normal`.
pub(crate) fn dry(point: DVec3, normal: DVec3) -> RoadPoint {
    RoadPoint {
        point,
        normal,
        grip: 1.0,
        sliding: Savkoor::DRY,
        young: Pascals::new(ASPHALT_MODULUS),
        poisson: ASPHALT_POISSON,
        soil: None,
        on: None,
    }
}
