//! A trailed sprayer of 3,000 L with a 24 m boom (`docs/catalogue/farm.md`, `spray_boom`; `coverage-machines.md`, the trailed sprayer): what ruts and a bank under
//! its wheels do to the ends of its boom, and what that does to the dose on the crop.
//!
//! - **The boom** ([`boom`]) is ten pieces of truss hung end to end by their bending stiffness, so it whips forward and back and up and down, with a tip at each
//!   end that breaks away on its hinge when it strikes a post and swings back.
//! - **Its suspension** is a pendulum: the boom hangs from a pivot over its middle on weak centring springs and a damper, the whole on a sprung
//!   carriage. It lies level under a sprayer that rolls faster than it swings, and follows a slope only by its springs' share.
//! - **The sprayer** rolls on its two tyres behind a drawbar; its liquid slops in the tank ([`kn_storage::tank`]) and runs out through the nozzles.
//! - **The dose**: 48 nozzles half a metre apart give a steady flow, so a tip that swings forward lays less on the ground it hurries over, and one that swings back
//!   more ([`dose`]). That, and not its height, is most of what a boom's whipping does (Langenakens, Ramon and De Baerdemaeker, "A model for measuring the
//!   effect of tire pressure and driving speed on horizontal sprayer boom movements and spray patterns", Transactions of the ASAE 38(1), 1995).
//!
//! The tractor is a drive that keeps its speed. The masses and tubes are **estimates** of the class.

mod boom;
mod build;
mod dose;

use kn_couple_traction::{Road, RoadPoint, Tyre};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointId, JointMotion, World};
use kn_storage::tank::Tank;
use kn_units::CubicMeters;

use crate::lod::car::dry;
use boom::Side;
use dose::Laid;

/// The step, s, and gravity, m/s².
const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
/// How fast it is driven, m/s (8 km/h), and how fast the tractor comes up to that, m/s²; and its pull, N.
const SPEED: f64 = 8.0 / 3.6;
const COMES: f64 = 0.8;
const PULLS: f64 = 4.0e4;
/// The wheels' track, m.
const TRACK: f64 = 1.8;
/// The carriage's spring, N/m, and damper, N·s/m: 1 Hz under the boom, 0.3 of critical.
const RIDES: (f64, f64) = (23_000.0, 2_200.0);
/// The pivot over the boom's middle, m; the centring springs as a share of what the pendulum's own weight does; and the damper, N·m·s: 0.3 of critical.
const PIVOT: f64 = 0.5;
const CENTRES: f64 = 0.3;
const DAMPS: f64 = 4_400.0;
/// The pivot pinned: what holds it, N·m a rad and its damping.
const PINNED: (f64, f64) = (3.0e6, 6.0e4);
/// Where the ground changes, m ahead of the wheels, and for how far it does; over how far the bank comes up; how high the bank and the ruts' crests are, m; and
/// how long a rut is, m.
const FROM: f64 = 12.0;
const LONG: f64 = 80.0;
const RAMP: f64 = 3.0;
const BANK: f64 = 0.10;
const RUT: (f64, f64) = (0.08, 5.0);

/// The ground it is driven over.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Lies {
    /// Level.
    #[default]
    Level,
    /// Its right wheel climbs a bank and stays there.
    Bank,
    /// Ruts, one wheel up where the other is down.
    Ruts,
}

impl Lies {
    /// The next, round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Level => Self::Bank,
            Self::Bank => Self::Ruts,
            Self::Ruts => Self::Level,
        }
    }

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Level => "level ground",
            Self::Bank => "a bank under its right wheel",
            Self::Ruts => "ruts",
        }
    }

    /// How high it is under the wheel on the `right` or the left, `on` m past where it changes, and its slope there.
    fn at(self, on: f64, right: bool) -> (f64, f64) {
        // Everything comes up from level ground and goes back to it.
        let ease =
            |s: f64| if (0.0..1.0).contains(&s) { (s * s * (3.0 - 2.0 * s), 6.0 * s * (1.0 - s)) } else { (1.0, 0.0) };
        if !(0.0..LONG).contains(&on) {
            return (0.0, 0.0);
        }
        let back = LONG - on;
        let ((up, rises), way) = if on < back { (ease(on / RAMP), 1.0) } else { (ease(back / RAMP), -1.0) };
        let rises = way * rises / RAMP;
        match self {
            Self::Bank if right => (BANK * up, BANK * rises),
            Self::Ruts => {
                let k = 2.0 * core::f64::consts::PI / RUT.1;
                let side = if right { 0.5 } else { -0.5 };
                let (y, dy) = (0.5 - side * libm::cos(k * on), side * k * libm::sin(k * on));
                (RUT.0 * y * up, RUT.0 * (dy * up + y * rises))
            }
            _ => (0.0, 0.0),
        }
    }
}

/// The ground, from where it changes.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Field {
    lies: Lies,
    from: f64,
}

impl Road for Field {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let (y, dy) = self.lies.at(at.x - self.from, at.z > 0.0);
        Some(dry(DVec3::new(at.x, y, at.z), DVec3::new(-dy, 1.0, 0.0).normalize()))
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SprayerReading {
    /// How far it has come, m, and how fast it goes, m/s.
    pub along: (f64, f64),
    /// How far the sprayer and its boom lean to the right, rad.
    pub leans: (f64, f64),
    /// How far its left and its right nozzle at the end are over the ground, m.
    pub ends: [f64; 2],
    /// How far they run ahead of the boom's middle, m.
    pub ahead: [f64; 2],
    /// How far each tip is swung back on its hinge, rad.
    pub swung: [f64; 2],
    /// The bending at the root of each half, fore and aft with up and down, N·m.
    pub root: [f64; 2],
    /// The least and the most that any patch of the crop had of what it should, over the last ten metres sprayed, and how unevenly they had it (the standard deviation).
    pub dose: (f64, f64, f64),
    /// What is left in the tank, L, and how hard it pushes the tank forward, N.
    pub tank: (f64, f64),
}

/// The sprayer behind its tractor.
pub struct Sprayer {
    /// The world.
    pub world: World,
    parts: Parts,
    field: Field,
    /// What shows the ground its wheels go over, where it is not level.
    boards: Vec<BodyId>,
    laid: Laid,
    pinned: bool,
    spraying: bool,
    stops: bool,
    goes: f64,
    time: f64,
    reading: SprayerReading,
}

/// Its bodies, joints and rows.
struct Parts {
    tractor: BodyId,
    drives: ExternalRowId,
    chassis: BodyId,
    tyres: [Tyre; 2],
    vessel: BodyId,
    tank: Tank,
    /// The chassis's speed the step before, m/s.
    before: DVec3,
    /// The pendulum's pivot with what pins it.
    pivot: (JointId, ExternalRowId),
    centre: BodyId,
    sides: [Side; 2],
}

impl Sprayer {
    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> SprayerReading {
        self.reading
    }

    /// The ground ahead of it.
    #[must_use]
    pub const fn lies(&self) -> Lies {
        self.field.lies
    }

    /// Its wheels, each with its tyre's radius and width, m.
    #[must_use]
    pub fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        let size = |t: &Tyre| [t.size().free.value(), t.size().width.value()];
        self.parts.tyres.iter().map(|t| (t.wheel(), size(t))).collect()
    }

    /// Where its boom's middle is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.parts.centre).map_or(DVec3::ZERO, |p| p.position)
    }

    /// Its tractor, how high the middle of that stands, m, its drawbar's pin from there, and how far it has gone, m, and goes, m/s.
    #[must_use]
    pub fn pulled(&self) -> (BodyId, f64, DVec3, [f64; 2]) {
        let (stands, pin) = build::STANDS;
        let along = self.world.pose(self.parts.tractor).map_or(0.0, |p| p.position.x);
        (self.parts.tractor, stands, pin, [along, self.goes])
    }

    /// Its boom's pieces, from the middle out, each a truss.
    pub fn boom(&self) -> impl Iterator<Item = BodyId> {
        core::iter::once(self.parts.centre).chain(self.parts.sides.iter().flat_map(Side::pieces))
    }

    /// Where its nozzles are, m, in the world.
    #[must_use]
    pub fn nozzles(&self) -> Vec<DVec3> {
        self.parts.sides.iter().flat_map(|s| s.nozzles(&self.world)).collect()
    }

    /// Its chassis, and from the middle of that the pin it is towed by, m.
    #[must_use]
    pub const fn towed(&self) -> (BodyId, DVec3) {
        (self.parts.chassis, build::TOWS)
    }

    /// Its tank.
    #[must_use]
    pub const fn vessel(&self) -> BodyId {
        self.parts.vessel
    }

    /// Whether the pendulum is pinned, whether it sprays, and whether it has been stopped.
    #[must_use]
    pub const fn set(&self) -> [bool; 3] {
        [self.pinned, self.spraying, self.stops]
    }

    /// Lays `lies` ahead of it, from [`FROM`] m on.
    pub fn lay(&mut self, lies: Lies) {
        let wheels = self.parts.tyres.iter().filter_map(|t| self.world.pose(t.wheel()));
        let from = wheels.map(|w| w.position.x).fold(f64::NEG_INFINITY, f64::max) + FROM;
        self.field = Field { lies, from };
        for old in core::mem::take(&mut self.boards) {
            self.world.remove_body(old);
        }
        self.boards = build::boards(&mut self.world, self.field);
    }

    /// Pins the pendulum to the sprayer, or lets it swing.
    pub const fn pin(&mut self) {
        self.pinned = !self.pinned;
    }

    /// Stops the tractor, or drives on.
    pub const fn stop(&mut self) {
        self.stops = !self.stops;
    }

    /// Opens or shuts the nozzles.
    pub fn spray(&mut self) {
        self.spraying = !self.spraying;
        self.laid.begin();
    }

    /// Drives a post into the ground 6 m ahead of its boom, where the right tip will meet it.
    pub fn post(&mut self) -> bool {
        let Some(at) = self.world.pose(self.parts.centre) else { return false };
        build::post(&mut self.world, DVec3::new(at.position.x + 6.0, 0.0, boom::REACH - 0.4)).is_some()
    }

    fn turned(&self, joint: JointId) -> f64 {
        match self.world.joint_motion(joint) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => 0.0,
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let to = if self.stops { 0.0 } else { SPEED };
        self.goes += (to - self.goes).clamp(-2.0 * COMES * DT, COMES * DT);
        let drive = ExternalKind::Bounded { cap: PULLS, slope: 0.0, rate: self.goes };
        self.world.set_external_row(self.parts.drives, drive);
        let pin = if self.pinned {
            ExternalKind::Compliant {
                stiffness: PINNED.0,
                damping: PINNED.1,
                position: self.turned(self.parts.pivot.0),
                least: f64::NEG_INFINITY,
                most: f64::INFINITY,
            }
        } else {
            ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }
        };
        self.world.set_external_row(self.parts.pivot.1, pin);
        for side in &self.parts.sides {
            side.latch(&mut self.world);
        }
        for t in &mut self.parts.tyres {
            t.prepare(&mut self.world, &self.field);
        }
        self.world.step();
        for t in &mut self.parts.tyres {
            t.finish(&self.world);
        }
        let push = self.slop();
        self.time += DT;
        self.sprays();
        self.read(push);
    }

    /// The liquid after a step: how it moved in its tank, whose push acts in the next one, N forward.
    fn slop(&mut self) -> f64 {
        let p = &mut self.parts;
        let (Some(pose), Some((v, _))) = (self.world.pose(p.vessel), self.world.velocity(p.vessel)) else { return 0.0 };
        let felt = pose.rotation.inverse() * ((v - p.before) / DT + DVec3::Y * G);
        p.before = v;
        let pushes = p.tank.advance(felt, DT).push;
        for (force, at) in pushes {
            self.world.apply_force(p.vessel, pose.rotation * force, pose.transform_point(at));
        }
        pushes[0].0.x
    }

    /// What its nozzles lay in a step, out of its tank.
    fn sprays(&mut self) {
        let nozzles = self.parts.sides.iter().flat_map(|s| s.nozzles(&self.world));
        let at: Vec<f64> = nozzles.map(|p| p.x).collect();
        if !self.spraying || self.parts.tank.starved() {
            return;
        }
        self.laid.lay(&at, DT);
        let drawn = dose::FLOW * f64::from(u32::try_from(at.len()).unwrap_or(0)) * DT;
        let left = build::litres(&self.parts.tank) - 1e3 * drawn;
        self.parts.tank.set_liquid(CubicMeters::new(1e-3 * left.max(0.0)));
        let _ = build::fills(&mut self.world, self.parts.vessel, &self.parts.tank);
    }

    fn read(&mut self, push: f64) {
        let p = &self.parts;
        let x = self.world.pose(p.tractor).map_or(0.0, |q| q.position.x);
        let lean = |b: BodyId| {
            self.world.pose(b).map_or(0.0, |q| {
                let across = q.rotation * DVec3::Z;
                -libm::asin(across.y.clamp(-1.0, 1.0))
            })
        };
        let middle = self.world.pose(p.centre).map_or(DVec3::ZERO, |q| q.position);
        let ends = p.sides.each_ref().map(|s| s.nozzles(&self.world).last().unwrap_or(DVec3::ZERO));
        self.reading = SprayerReading {
            along: (x, self.world.velocity(p.tractor).map_or(0.0, |(v, _)| v.x)),
            leans: (lean(p.chassis), lean(p.centre)),
            ends: ends.map(|e| e.y),
            ahead: ends.map(|e| e.x - middle.x),
            swung: p.sides.each_ref().map(|s| s.swung(&self.world)),
            root: p.sides.each_ref().map(|s| s.root(&self.world)),
            dose: self.laid.evenness(),
            tank: (build::litres(&p.tank), push),
        };
    }
}

#[cfg(test)]
mod tests;
