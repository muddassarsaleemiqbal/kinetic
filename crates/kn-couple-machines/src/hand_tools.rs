//! Tools that a hand works by a lever: a hydraulic jack and a spanner on a nut (`docs/catalogue/tools.md` `jack`, `wrench_set`; decisions §1215).
//!
//! Both are a lever that something holds up to a torque and lets through past it, once it is worked one way, and that comes back free the other way: a pump's piston on oil that its
//! valves pass one way, a ratchet's pawl on a nut that turns. [`Catch`] is that lever's row; what it lets through is what the pump delivers or the nut is turned.
//!
//! - **The jack** ([`Jack`]): the pump's piston, `a` across on an arm `r` of the lever, pushes its oil under the ram, `A` across, through a valve that opens at the load's pressure
//!   `p = F / A`. So the lever is `p a r` stiff and no more, a stroke of `θ` lifts `a r θ / A`, and what the hand puts in is what the load gains. The ram stands on a column of oil that
//!   gives (its bulk modulus). A safety valve lets the pump's oil by past the rated load, and opened, the release valve lets the ram down as `√p` drives the oil through it.
//! - **The spanner** ([`Spanner`]): the nut resists as [`Nut::resists`] has it, more with each degree, and is turned by what the row lets through; a torque wrench clicks at its setting.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_structure::Nut;
use kn_units::{CubicMeters, Meters, NewtonMeters, Pascals, Radians, SquareMeters};

/// How far a lever gives before what holds it lets go, rad, and the least torque its spring is reckoned from, N·m (estimates: a handle's bend and the pump's own oil).
const GIVES: f64 = 0.02;
const LEAST: f64 = 2.0;
/// A lever's damping over its stiffness, s (an estimate).
const DAMPS: f64 = 0.01;
/// Hydraulic oil's bulk modulus with the air it always holds, Pa, and its density, kg/m³; an orifice's discharge.
const BULK: f64 = 1.0e9;
const OIL: f64 = 870.0;
const FLOWS: f64 = 0.62;
/// The ram's damping over its stiffness, s (an estimate).
const RAM_DAMPS: f64 = 2e-2;

/// A lever held up to a torque one way, and free the other.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Catch {
    row: ExternalRowId,
    /// The lever's angle at which what holds it is slack, rad, worked one way being up.
    slack: f64,
    /// Its stiffness as the row has it, N·m/rad, and the most it holds, N·m.
    stiffness: f64,
    most: f64,
}

impl Catch {
    /// Between `lever` and `base`, about the world's `axis`, which the lever turns about as it is worked; slack at `angle`.
    fn new(world: &mut World, (lever, base): (BodyId, BodyId), axis: DVec3, angle: f64) -> Option<Self> {
        let side = |body: BodyId, moment: DVec3| {
            let point = world.pose(body)?.position;
            Some(RowSide::Body { body, force: DVec3::ZERO, point, moment })
        };
        let sides = [side(lever, axis)?, side(base, -axis)?];
        let row = world.add_external_row(&sides, Self::kind(1.0, 0.0, 0.0)).ok()?;
        Some(Self { row, slack: angle, stiffness: 0.0, most: 0.0 })
    }

    /// The row of a spring wound up by `wound`, against its winding.
    const fn kind(stiffness: f64, wound: f64, most: f64) -> ExternalKind {
        let damping = stiffness * DAMPS;
        ExternalKind::Compliant { stiffness, damping, position: wound, least: -most, most: 0.0 }
    }

    /// The torque it holds with, N·m.
    fn torque(&self, world: &World) -> f64 {
        -world.external_row_force(self.row).unwrap_or(0.0)
    }

    /// After a step to `angle`: how far the lever was let through, rad.
    fn passed(&mut self, world: &World, angle: f64) -> f64 {
        let torque = self.torque(world);
        // At its most it slides on, wound no further than that takes; slack, it follows the lever back.
        let wound = if self.stiffness > 0.0 { torque / self.stiffness } else { 0.0 };
        let held = angle - self.slack;
        if torque >= 0.999 * self.most && held > wound {
            let through = held - wound;
            self.slack += through;
            return through;
        }
        self.slack = self.slack.min(angle);
        0.0
    }

    /// Before the next: holds up to `most`, the lever at `angle`.
    fn hold(&mut self, world: &mut World, angle: f64, most: f64) {
        // A stiffer spring keeps the torque it had.
        let stiffness = most.max(LEAST) / GIVES;
        let wound = (angle - self.slack).max(0.0) * if stiffness > 0.0 { self.stiffness / stiffness } else { 1.0 };
        if self.stiffness > 0.0 {
            self.slack = angle - wound.min(most / stiffness);
        }
        (self.stiffness, self.most) = (stiffness, most);
        world.set_external_row(self.row, Self::kind(stiffness, (angle - self.slack).max(0.0), most));
    }
}

/// A hydraulic jack's sizes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JackSpec {
    /// The pump's piston, across, and how far from the lever's pivot it is pinned.
    pub pump: SquareMeters,
    /// See `pump`.
    pub arm: Meters,
    /// The ram, across, and how far it goes.
    pub ram: SquareMeters,
    /// See `ram`.
    pub stroke: Meters,
    /// What its safety valve opens at.
    pub rated: Pascals,
    /// The release valve, across, as far open as somebody dares.
    pub release: SquareMeters,
    /// The oil under the ram when it is down.
    pub dead: CubicMeters,
}

impl JackSpec {
    /// A workshop's, for 2 t: an 18 mm pump on a 60 mm arm, a 30 mm ram that goes 0.35 m.
    pub const TWO_TONNES: Self = Self {
        pump: SquareMeters::new(2.545e-4),
        arm: Meters::new(0.06),
        ram: SquareMeters::new(7.069e-4),
        stroke: Meters::new(0.35),
        rated: Pascals::new(2.77e7),
        release: SquareMeters::new(8e-7),
        dead: CubicMeters::new(4e-5),
    };

    /// How far a lever's turn of a radian lifts.
    #[must_use]
    pub fn lifts(&self) -> Meters {
        Meters::new(self.pump.value() * self.arm.value() / self.ram.value())
    }
}

/// A jack: its lever and its ram, each on a base of its own or the same.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Jack {
    /// Its sizes.
    pub spec: JackSpec,
    catch: Catch,
    ram: ExternalRowId,
    /// The oil pumped under the ram, m³.
    oil: f64,
    /// Whether its release valve is open.
    pub open: bool,
}

impl Jack {
    /// A jack of `spec` whose `lever` turns on `base` about the world's `axis` as it is pumped, at `angle` now, and whose `ram`, all the way down, slides up on it.
    #[must_use]
    pub fn new(
        world: &mut World,
        spec: JackSpec,
        (lever, ram, base): (BodyId, BodyId, BodyId),
        (axis, angle): (DVec3, Radians),
    ) -> Option<Self> {
        let catch = Catch::new(world, (lever, base), axis, angle.value())?;
        let point = world.pose(ram)?.position;
        let sides = [
            RowSide::Body { body: ram, force: DVec3::Y, point, moment: DVec3::ZERO },
            RowSide::Body { body: base, force: DVec3::NEG_Y, point, moment: DVec3::ZERO },
        ];
        let ram = world.add_external_row(&sides, ExternalKind::Unilateral { gap: 0.0 }).ok()?;
        Some(Self { spec, catch, ram, oil: 0.0, open: false })
    }

    /// The oil's pressure under the ram.
    #[must_use]
    pub fn pressure(&self, world: &World) -> Pascals {
        Pascals::new(world.external_row_force(self.ram).unwrap_or(0.0).max(0.0) / self.spec.ram.value())
    }

    /// Before the world's step: the lever at `angle` and the ram out by `out`, as the last step left them.
    pub fn step(&mut self, world: &mut World, angle: Radians, out: Meters) {
        let (s, h) = (self.spec, world.settings().step.value());
        let (area, pressure) = (s.ram.value(), self.pressure(world).value());
        let through = self.catch.passed(world, angle.value()) * s.arm.value() * s.pump.value();
        if pressure < s.rated.value() {
            self.oil = (self.oil + through).min(s.stroke.value() * area);
        }
        if self.open {
            let leaves = FLOWS * s.release.value() * det::sqrt(2.0 * pressure / OIL) * h;
            self.oil = (self.oil - leaves).max(0.0);
        }
        // The ram stands on the oil, which gives, and does not draw it up.
        let stiffness = BULK * area * area / (s.dead.value() + self.oil);
        let kind = ExternalKind::Compliant {
            stiffness,
            damping: stiffness * RAM_DAMPS,
            position: out.value() - self.oil / area,
            least: 0.0,
            most: 2.0 * s.rated.value() * area,
        };
        world.set_external_row(self.ram, kind);
        self.catch.hold(world, angle.value(), pressure.min(s.rated.value()) * s.pump.value() * s.arm.value());
    }
}

/// A ratchet spanner on a nut, with a torque that it clicks at.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spanner {
    /// The nut it is on.
    pub nut: Nut,
    /// What it is set to.
    pub set: NewtonMeters,
    catch: Catch,
    clicked: bool,
}

impl Spanner {
    /// One set to `set` on `nut`, its `lever` turning about the world's `axis` against `base` as it tightens, at `angle` now.
    #[must_use]
    pub fn new(
        world: &mut World,
        (nut, set): (Nut, NewtonMeters),
        bodies: (BodyId, BodyId),
        (axis, angle): (DVec3, Radians),
    ) -> Option<Self> {
        Some(Self { nut, set, catch: Catch::new(world, bodies, axis, angle.value())?, clicked: false })
    }

    /// Whether it has clicked: the torque on it reached its setting.
    #[must_use]
    pub const fn clicked(&self) -> bool {
        self.clicked
    }

    /// The torque it turns the nut with.
    #[must_use]
    pub fn torque(&self, world: &World) -> NewtonMeters {
        NewtonMeters::new(self.catch.torque(world))
    }

    /// Before the world's step: its lever at `angle`, as the last step left it.
    pub fn step(&mut self, world: &mut World, angle: Radians) {
        self.clicked |= self.torque(world) >= self.set;
        let through = self.catch.passed(world, angle.value());
        if through > 0.0 {
            self.nut.turn(Radians::new(through));
        }
        self.catch.hold(world, angle.value(), self.nut.resists(true).value());
    }
}
