//! DT-05 on tyres (bench 4's split-μ station): a driven axle on a split-μ road, its left tyre on a surface of
//! friction 0.8 and its right on one of 0.1, through an open, helical, clutch-pack or locked differential
//! (`machines-drivetrain.md` §5.2; Gillespie, *Fundamentals of Vehicle Dynamics*, 1992, ch. 2; Naunheimer et al.,
//! *Automotive Transmissions*, 2nd ed., 2011, ch. 7).
//!
//! The axle's housing hangs on a vertical slider from a fixed base, so its tyres carry their load and it stands still
//! against its own grip, as a stalled vehicle does; its two 205/55R16 tyres stand on the road through
//! `kn_couple_traction::Tyre`'s rows, 5 kN each (DT-05's Coulomb rig's load, `kn-couple-machines`' `tests/diff.rs`).
//! The road's grip on each side is the tyre's own peak friction scaled to the side's `μ`, so each tyre's patch holds
//! `μ F_z` at its peak. The carrier is driven by a torque rising at 500 N·m/s until a wheel breaks away (spins at
//! [`SPUN`]); then it falls at the same rate to none, rests for [`SETTLE`] and rises again, round and round, so the
//! lab's station shows breakaway after breakaway.

use kn_couple_machines::DrivelineLink;
use kn_couple_traction::{ASPHALT_MODULUS, ASPHALT_POISSON, Road, RoadPoint, Tyre};
use kn_drivetrain::differential::{Bias, Differential};
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Settings,
    Shape, World,
};
use kn_tyre::brush::Savkoor;
use kn_tyre::size::{Designation, Generated};
use kn_units::{KilogramMetersSquared, Kilograms, NewtonMeters, NewtonSecondsPerMeter, Newtons, Pascals, Seconds};

const DT: f64 = 1.0 / 240.0;
/// Each tyre's load, N.
pub const LOAD: f64 = 5_000.0;
/// The two sides' friction: left, right.
pub const MU: [f64; 2] = [0.8, 0.1];
/// The carrier's torque rises this fast, N·m/s.
pub const RISE: f64 = 500.0;
/// The weight settles on the tyres for this long before the carrier is driven, s.
pub const SETTLE: f64 = 1.0;
/// A wheel has broken away once it spins this fast, rad/s: the housing stands still, so any spin is slip (an
/// estimate, about 0.16 m/s at the rim, well past the brush tyre's peak).
pub const SPUN: f64 = 0.5;
/// The differentials the lab's station steps round: DT-05's open, helical (TBR 3) and clutch pack (50 N·m preload,
/// ramps 0.3), and the open one locked.
pub const STATIONS: [&str; 4] = ["open", "helical, TBR 3", "clutch pack, 50 N·m and 0.3", "locked"];
/// The track, m.
const TRACK: f64 = 1.5;
/// A wheel's mass (kg) and its polar moment (kg·m²): a 16-inch steel wheel and its tyre (the traction cases' car's).
const WHEEL: (f64, f64) = (20.0, 1.0);

/// A road split down its middle: friction `left` toward `+z`, `right` toward `−z`, as a share of each tyre's own
/// peak (`grip` is the friction over the reference road's).
struct Split {
    grip: [f64; 2],
}

impl Road for Split {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let [left, right] = self.grip;
        Some(RoadPoint {
            point: DVec3::new(at.x, 0.0, at.z),
            normal: DVec3::Y,
            grip: if at.z >= 0.0 { left } else { right },
            sliding: Savkoor::DRY,
            young: Pascals::new(ASPHALT_MODULUS),
            poisson: ASPHALT_POISSON,
            soil: None,
            on: None,
        })
    }
}

/// What the axle shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxleReading {
    /// Time, s.
    pub time: f64,
    /// The torque driving the carrier, N·m.
    pub applied: f64,
    /// The differential's torque on its carrier, N·m.
    pub carrier: f64,
    /// Its torques on the left and right half-shafts, N·m.
    pub wheels: [f64; 2],
    /// The road's force along each tyre's heading, N.
    pub traction: [f64; 2],
    /// Each tyre's load, N.
    pub loads: [f64; 2],
    /// The wheels' speeds, rad/s, positive rolling forward.
    pub spins: [f64; 2],
}

/// The split-μ axle.
pub struct SplitAxle {
    world: World,
    line: Driveline,
    link: Option<DrivelineLink>,
    joints: Vec<JointId>,
    carrier: Shaft,
    diff: Handle<Differential>,
    tyres: [Tyre; 2],
    road: Split,
    time: f64,
    /// The carrier's torque, N·m, whether it is falling, and when it may next rise, s.
    applied: f64,
    falling: bool,
    rest: f64,
    reading: AxleReading,
}

fn add(world: &mut World, (mass, size): (f64, DVec3), inertia: [f64; 3], pose: Pose) -> Option<BodyId> {
    let shape = Shape::cuboid(size);
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let id = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).ok()?;
    world.set_group(id, 1);
    Some(id)
}

impl SplitAxle {
    /// The axle with its differential `bias`ed, locked or not. `None` if a part cannot be built.
    #[must_use]
    pub fn new(bias: Bias, locked: bool) -> Option<Self> {
        let mut world = World::new(Settings { step: Seconds::new(DT), ..Settings::default() });
        let size = Generated::from(&Designation::parse("205/55R16 91V")?, None)?;
        let r0 = size.free.value();
        let g = -world.settings().gravity.y;
        let housing_mass = 2.0 * LOAD / g - 2.0 * WHEEL.0;
        let base = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY);
        let base = world.add_body(&base).ok()?;
        world.set_group(base, 1);
        let centre = DVec3::new(0.0, r0, 0.0);
        let housing =
            add(&mut world, (housing_mass, DVec3::new(0.3, 0.3, 1.5)), [200.0, 200.0, 20.0], Pose::at(centre))?;
        // The housing's heave damped at 0.3 of critical on the two tyres' springs (a suspension's, Gillespie ch. 5).
        let k = 2.0 * size.spring.stiffness(size.placard);
        let damper = Compliance {
            linear_damping: NewtonSecondsPerMeter::new(2.0 * 0.3 * libm::sqrt(k * 2.0 * LOAD / g)),
            ..Compliance::default()
        };
        let slide = JointDesc::new(JointKind::Slider { limits: None }, centre, DVec3::ZERO, DVec3::Y);
        world.add_joint(base, housing, &slide.with_compliance(damper)).ok()?;
        let mut line = Driveline::new();
        let carrier_body = add(&mut world, (1.0, DVec3::splat(0.2)), [0.2, 0.2, 0.3], Pose::at(centre))?;
        let hinge = |anchor: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, anchor, DVec3::ZERO, -DVec3::Z);
        let mut joints = vec![world.add_joint(housing, carrier_body, &hinge(DVec3::ZERO)).ok()?];
        let carrier = line.shaft();
        let mut tyres = Vec::with_capacity(2);
        let peak = size.load.friction_at(Newtons::new(LOAD))[0];
        let mut grip = [0.0; 2];
        for (k, z) in [1.0, -1.0].into_iter().enumerate() {
            let at = centre + DVec3::Z * (z * TRACK / 2.0);
            let (m, polar) = WHEEL;
            let wheel = add(&mut world, (m, DVec3::splat(0.2)), [0.6, 0.6, polar], Pose::at(at))?;
            let hub = world.add_joint(housing, wheel, &hinge(at - centre)).ok()?;
            joints.push(hub);
            tyres.push(Tyre::new(&mut world, (wheel, hub), DVec3::Z, size, size.placard).ok()?);
            if let Some(g) = grip.get_mut(k) {
                *g = MU.get(k).copied().unwrap_or(0.0) / peak;
            }
        }
        let (left, right) = (line.shaft(), line.shaft());
        let mut diff = Differential::new(&mut line, carrier, (left, right), bias);
        diff.set_locked(locked);
        let diff = line.add(diff);
        Some(Self {
            world,
            line,
            link: None,
            joints,
            carrier,
            diff,
            tyres: tyres.try_into().ok()?,
            road: Split { grip },
            time: 0.0,
            applied: 0.0,
            falling: false,
            rest: SETTLE,
            reading: AxleReading::default(),
        })
    }

    /// The axle with the lab station's differential `k` (of [`STATIONS`]). `None` past the last, or if a part cannot be
    /// built.
    #[must_use]
    pub fn station(k: usize) -> Option<Self> {
        match k {
            0 => Self::new(Bias::Open, false),
            1 => Self::new(Bias::Helical { tbr: 3.0 }, false),
            2 => Self::new(Bias::ClutchPack { preload: NewtonMeters::new(50.0), ramp: 0.3 }, false),
            3 => Self::new(Bias::Open, true),
            _ => None,
        }
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> AxleReading {
        self.reading
    }

    /// Each tyre's rolling radius under its load as the rows hold it, m: its free radius less its deflection.
    #[must_use]
    pub fn radius(&self) -> [f64; 2] {
        self.tyres.each_ref().map(|t| {
            let s = t.size();
            s.free.value() - s.spring.deflection(t.load(), s.placard).value()
        })
    }

    fn spin(&self, k: usize) -> f64 {
        match self.joints.get(k).and_then(|&j| self.world.joint_motion(j)) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        }
    }

    /// One 240 Hz step: the carrier's torque, the tyres' rows, the world.
    pub fn step(&mut self) {
        if self.link.is_none() {
            self.link = DrivelineLink::new(&mut self.world, &mut self.line, &self.joints).ok();
        }
        if self.falling {
            self.applied = (self.applied - RISE * DT).max(0.0);
            if self.applied <= 0.0 {
                self.falling = false;
                self.rest = self.time + SETTLE;
            }
        } else if self.time + DT > self.rest {
            self.applied += RISE * DT;
        }
        let applied = self.applied;
        self.line.apply(self.carrier, applied, 0.0);
        for t in &mut self.tyres {
            t.prepare(&mut self.world, &self.road);
        }
        if let Some(l) = &mut self.link {
            l.before(&mut self.world, &mut self.line);
        }
        self.world.step();
        if let Some(l) = &mut self.link {
            l.after(&self.world, &mut self.line);
        }
        for t in &mut self.tyres {
            t.finish(&self.world);
        }
        self.time += DT;
        let d = self.line.get(self.diff);
        self.reading = AxleReading {
            time: self.time,
            applied,
            carrier: d.map_or(0.0, |d| -d.carrier_torque().value()),
            wheels: d.map_or([0.0; 2], |d| d.wheel_torques().map(|t| t.value())),
            traction: self.tyres.each_ref().map(|t| t.force()[0].value()),
            loads: self.tyres.each_ref().map(|t| t.load().value()),
            spins: [self.spin(1), self.spin(2)],
        };
        if !self.falling && self.reading.spins.iter().any(|w| w.abs() > SPUN) {
            self.falling = true;
        }
    }
}

#[cfg(test)]
mod tests;
