//! What holds two bodies together along a third one's own axis, an anti-roll bar or a rod on a slide's guide; and a rod with a
//! ball at each end.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_suspension::rod::Rod;
use kn_suspension::spring::AntiRoll;
use kn_units::Meters;

use super::{IDLE, about, line, point};
use crate::coupler_rows::Hitch;

/// The share of critical its own steel and its rubbers damp a bar or a rod by: an estimate.
const DAMPED: f64 = 0.05;

/// Two bodies held from moving apart along an axis of a third, which bears the couple of it: an anti-roll bar's two carriers
/// along the body's up, or a rack's end and a steering arm along the rack where the wheel's carrier slides rather than swings
/// and a rod's own swing would steer it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rolled {
    body: BodyId,
    axis: DVec3,
    ends: [Hitch; 2],
    row: ExternalRowId,
    /// How much further along the first end stands than the second with nothing on it, m: a rod's adjuster sets it.
    pub rest: f64,
    kind: (f64, f64),
    /// The most it holds, N, before what ties an end to it breaks; none where nothing breaks it.
    #[serde(default)]
    pub holds: Option<f64>,
    /// The steel of one that bends as it is pushed too hard; none where it doesn't.
    #[serde(default)]
    pub rod: Option<Rod>,
    broken: bool,
}

impl Rolled {
    /// `bar` on `body`, whose own way up is `up`, at rest as its `ends` stand on their carriers of `mass`, kg.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`], and [`JointError::NoSuchBody`] for a body that is gone.
    pub fn bar(
        world: &mut World,
        (body, up): (BodyId, DVec3),
        ends: [Hitch; 2],
        (bar, mass): (AntiRoll, f64),
    ) -> Result<Self, JointError> {
        Self::new(world, (body, up), ends, (bar.rate().value(), mass))
    }

    /// `ends` held together along the `axis` of `body` as they stand, by a `stiffness`, N/m, that moves `mass`, kg.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`], and [`JointError::NoSuchBody`] for a body that is gone.
    pub fn new(
        world: &mut World,
        (body, axis): (BodyId, DVec3),
        ends: [Hitch; 2],
        (stiffness, mass): (f64, f64),
    ) -> Result<Self, JointError> {
        let (sides, apart) = Self::sides(world, (body, axis), ends).ok_or(JointError::NoSuchBody)?;
        let row = world.add_external_row(&sides, IDLE)?;
        let kind = (stiffness, 2.0 * DAMPED * libm::sqrt(stiffness * mass));
        Ok(Self { body, axis, ends, row, rest: apart, kind, holds: None, rod: None, broken: false })
    }

    /// The row's sides, along the axis on the first end and against it on the second with the body bearing the couple, and how
    /// much further along the first stands.
    fn sides(world: &World, (body, axis): (BodyId, DVec3), [a, b]: [Hitch; 2]) -> Option<([RowSide; 3], f64)> {
        let pose = world.pose(body)?;
        let along = pose.rotation * axis;
        let ((pa, _), (pb, _)) = (point(world, a)?, point(world, b)?);
        let sides = [
            RowSide::Body { body: a.body, force: along, point: pa, moment: DVec3::ZERO },
            RowSide::Body { body: b.body, force: -along, point: pb, moment: DVec3::ZERO },
            RowSide::Body { body, force: DVec3::ZERO, point: pose.position, moment: -(pa - pb).cross(along) },
        ];
        Some((sides, (pa - pb).dot(along)))
    }

    /// Sets it for a coming step. False where a body is gone or the world refused it.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        if self.broken {
            return true;
        }
        if self.holds.is_some_and(|most| self.force(world).abs() > most) {
            self.broken = true;
            return world.set_external_row(self.row, IDLE);
        }
        let Some((sides, apart)) = Self::sides(world, (self.body, self.axis), self.ends) else { return false };
        let (stiffness, damping) = self.kind;
        let [least, most] = self.bends(apart);
        let kind = ExternalKind::Compliant { stiffness, damping, position: apart - self.rest, least, most };
        world.set_external_row_sides(self.row, &sides) && world.set_external_row(self.row, kind)
    }

    /// The least and the most it pushes its first end along the axis with, its ends `apart`; what it has been squeezed or stretched past what it
    /// holds stays in it.
    fn bends(&mut self, apart: f64) -> [f64; 2] {
        let Some(rod) = &mut self.rod else { return [f64::NEG_INFINITY, f64::INFINITY] };
        let way = 1.0_f64.copysign(self.rest);
        // How much nearer its ends stand than at rest.
        let nearer = way * (self.rest - apart);
        let [pushed, pulled] = rod.holds().map(|n| n.value());
        let past = (nearer - pushed / self.kind.0).max(0.0) + (nearer + pulled / self.kind.0).min(0.0);
        if past != 0.0 {
            let was = rod.shorter;
            rod.squeezed(Meters::new(past));
            self.rest -= way * (rod.shorter - was).value();
        }
        let [pushed, pulled] = rod.holds().map(|n| n.value());
        if way > 0.0 { [-pulled, pushed] } else { [-pushed, pulled] }
    }

    /// Whether a link of it has broken: it ties nothing any more.
    #[must_use]
    pub const fn broken(&self) -> bool {
        self.broken
    }

    /// The force it held its ends together with over the last step, N, positive pushing the first along the axis.
    #[must_use]
    pub fn force(&self, world: &World) -> f64 {
        world.external_row_force(self.row).unwrap_or(0.0)
    }
}

/// A rod between two balls: a tie rod, a drag link, a trailing link.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TieRod {
    ends: [Hitch; 2],
    row: ExternalRowId,
    /// Its length unloaded, m: its adjuster sets it.
    pub length: f64,
    kind: (f64, f64),
}

impl TieRod {
    /// A rod of `stiffness` with its balls and what they are bolted to, N/m, as long as its `ends` stand apart, moving `mass`,
    /// kg.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`], and [`JointError::NoSuchBody`] for ends that are gone or on one another.
    pub fn new(world: &mut World, ends: [Hitch; 2], (stiffness, mass): (f64, f64)) -> Result<Self, JointError> {
        let line = line(world, ends).ok_or(JointError::NoSuchBody)?;
        let row = world.add_external_row(&line.sides, IDLE)?;
        let kind = (stiffness, 2.0 * DAMPED * libm::sqrt(stiffness * mass));
        Ok(Self { ends, row, length: line.length, kind })
    }

    /// Sets it for a coming step. False where a body is gone or the world refused it.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let Some(line) = line(world, self.ends) else { return false };
        let (stiffness, damping) = self.kind;
        let force = -stiffness * (line.length - self.length) - damping * line.rate;
        world.set_external_row_sides(self.row, &line.sides)
            && world.set_external_row(self.row, about(force, self.kind, line.rate))
    }

    /// The force it pushed its ends apart with over the last step, N.
    #[must_use]
    pub fn force(&self, world: &World) -> f64 {
        world.external_row_force(self.row).unwrap_or(0.0)
    }
}
