//! A coupled pair of knuckles: its hitches, its gear's state and its row.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_rail::coupler::Knuckle;
use kn_units::{Meters, Newtons, NewtonsPerMeter};

/// Where a coupler is fixed to a vehicle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hitch {
    /// The vehicle.
    pub body: BodyId,
    /// The knuckle's pivot in the body's own frame.
    pub point: DVec3,
}

/// Which line of its loop the draft gear is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Branch {
    /// In the slack: the gear is not loaded.
    #[default]
    Slack,
    /// Closing along the loading line.
    Closing,
    /// Held between the lines, its wedges stuck.
    Sticking,
    /// Opening along the returned line.
    Opening,
}

/// Two vehicles' knuckles coupled.
#[derive(Clone, Debug, PartialEq)]
pub struct Coupler {
    ends: [Hitch; 2],
    knuckle: Knuckle,
    /// The shank's stiffness in pull and buff.
    shank: f64,
    /// The hitches' distance with the slack centred.
    rest: f64,
    row: ExternalRowId,
    /// The gear's closure, and which way it is loaded: `1` in pull, `−1` in buff, `0` in the slack.
    closure: f64,
    side: f64,
    branch: Branch,
    /// The force along the line over the last step, positive pushing the vehicles apart.
    force: f64,
    broken: bool,
}

const IDLE: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// Two springs in series.
fn series(a: f64, b: f64) -> f64 {
    if a <= 0.0 || b <= 0.0 { 0.0 } else { a * b / (a + b) }
}

impl Coupler {
    /// The knuckles of `ends` coupled with `knuckle`, its slack centred at their distance now, its shank of stiffness
    /// `shank`; its row is added to `world`.
    ///
    /// # Errors
    ///
    /// The world's refusal of the row, a body that is not in it, a shank that is not stiff, or two hitches at one
    /// point.
    pub fn new(
        world: &mut World,
        ends: [Hitch; 2],
        knuckle: Knuckle,
        shank: NewtonsPerMeter,
    ) -> Result<Self, JointError> {
        let [a, b] = ends;
        let pa = world.pose(a.body).ok_or(JointError::NoSuchBody)?.transform_point(a.point);
        let pb = world.pose(b.body).ok_or(JointError::NoSuchBody)?.transform_point(b.point);
        let rest = (pb - pa).length();
        let k = shank.value();
        if rest.is_nan() || rest <= 0.0 || k.is_nan() || k <= 0.0 || !k.is_finite() {
            return Err(JointError::BadExternalRow);
        }
        let e = (pb - pa) / rest;
        let sides = [
            RowSide::Body { body: a.body, force: -e, point: pa, moment: DVec3::ZERO },
            RowSide::Body { body: b.body, force: e, point: pb, moment: DVec3::ZERO },
        ];
        let row = world.add_external_row(&sides, IDLE)?;
        Ok(Self {
            ends,
            knuckle,
            shank: k,
            rest,
            row,
            closure: 0.0,
            side: 0.0,
            branch: Branch::Slack,
            force: 0.0,
            broken: false,
        })
    }

    /// The hitches' points and the unit line from the first to the second, with their distance.
    fn line(&self, world: &World) -> Option<(DVec3, DVec3, DVec3, f64)> {
        let [a, b] = self.ends;
        let pa = world.pose(a.body)?.transform_point(a.point);
        let pb = world.pose(b.body)?.transform_point(b.point);
        let length = (pb - pa).length();
        let e = (pb - pa).try_normalize()?;
        Some((pa, pb, e, length))
    }

    /// The rate the hitches part at.
    fn rate(&self, world: &World) -> f64 {
        let Some((pa, pb, e, _)) = self.line(world) else { return 0.0 };
        let at = |hitch: Hitch, p: DVec3| {
            let (Some(pose), Some((v, w))) = (world.pose(hitch.body), world.velocity(hitch.body)) else {
                return DVec3::ZERO;
            };
            v + w.cross(p - pose.position)
        };
        let [a, b] = self.ends;
        (at(b, pb) - at(a, pa)).dot(e)
    }

    /// The gear's loading and returned forces at closure `g`, the loading line's slope, and its stroke.
    fn lines(&self, g: f64) -> (f64, f64, f64, f64) {
        let gear = self.knuckle.gear;
        let (p, top, stroke) = (gear.preload.value(), gear.solid.value(), gear.stroke.value());
        let slope = if stroke > 0.0 { (top - p) / stroke } else { 0.0 };
        let close = p + slope * g.clamp(0.0, stroke);
        (close, gear.returned * close, slope, stroke)
    }

    /// Sets the row for the coming step on the gear's branch. False where a vehicle is gone or the world refused it.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        if self.broken {
            return world.set_external_row(self.row, IDLE);
        }
        let Some((pa, pb, e, length)) = self.line(world) else { return false };
        let [a, b] = self.ends;
        let sides = [
            RowSide::Body { body: a.body, force: -e, point: pa, moment: DVec3::ZERO },
            RowSide::Body { body: b.body, force: e, point: pb, moment: DVec3::ZERO },
        ];
        let x = length - self.rest;
        let slack = self.knuckle.slack.value().abs();
        let (close, open, slope, stroke) = self.lines(self.closure);
        let k = self.shank;
        let returned = self.knuckle.gear.returned;
        // The loading and returned lines past the solid stop are the shank alone.
        let solid = self.closure >= stroke;
        let closing = if solid { k } else { series(slope, k) };
        // Opening, the gear follows its returned line down to its free length and no further: at closure 0 its
        // preload holds it, and the force falls to nothing through the shank. Within a step the line is the chord to
        // that free length, `open / g`, no shallower than the returned line's own slope.
        let g = self.closure;
        let opening = if solid {
            k
        } else if g > 0.0 {
            series((open / g).max(returned * slope), k)
        } else {
            k
        };
        // In pull the row's force is negative (drawing the vehicles together); `s` turns each branch to its side.
        let s = if self.side == 0.0 { if x >= 0.0 { 1.0 } else { -1.0 } } else { self.side };
        // The gear's spring and the shank: `F = −k (x_s − slack − g)` in pull, the stretch past the gear's closure.
        let stretch = s * x - slack - self.closure;
        let force = self.force.abs();
        let (stiffness, position, low, high) = match self.branch {
            Branch::Slack => (k, stretch, 0.0, self.knuckle.gear.preload.value()),
            Branch::Closing => (closing, close / closing, 0.0, f64::INFINITY),
            Branch::Sticking => (k, force / k, open, close),
            Branch::Opening => (opening, open / opening, 0.0, close),
        };
        // Written for pull, the force `−s F`: its bounds turn with it.
        let kind = ExternalKind::Compliant {
            stiffness,
            damping: 0.0,
            position: s * position,
            least: if s > 0.0 { -high } else { low },
            most: if s > 0.0 { -low } else { high },
        };
        world.set_external_row_sides(self.row, &sides) && world.set_external_row(self.row, kind)
    }

    /// After the step: the force, the gear's closure from the hitches' separation less the shank's stretch, and the
    /// branch from where the force stands between the gear's lines; a knuckle loaded past its shear breaks.
    pub fn finish(&mut self, world: &World) {
        if self.broken {
            return;
        }
        self.force = world.external_row_force(self.row).unwrap_or(0.0);
        if self.knuckle.shears(Newtons::new(self.force)) {
            self.broken = true;
            return;
        }
        let Some((_, _, _, length)) = self.line(world) else { return };
        let x = length - self.rest;
        let slack = self.knuckle.slack.value().abs();
        let pull = -self.force;
        let s = if pull > 0.0 {
            1.0
        } else if pull < 0.0 {
            -1.0
        } else if x >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let carried = pull.abs();
        let g = s * x - slack - carried / self.shank;
        // Whether the pair is moving further out of its slack on this side as the step ends: the gear closes on, or
        // sticks and opens as it backs off.
        let deeper = s * self.rate(world) > 0.0;
        let preload = self.knuckle.gear.preload.value();
        if carried <= 0.0 || (g <= 0.0 && carried < preload) {
            (self.closure, self.side, self.branch) = (0.0, 0.0, Branch::Slack);
            if carried > 0.0 {
                self.side = s;
            }
            return;
        }
        // The step's bounds were the lines at the closure it began with: a force at the returned one's slid open.
        let (_, open, _, stroke) = self.lines(self.closure);
        self.closure = g.clamp(0.0, stroke);
        self.side = s;
        self.branch = if deeper {
            Branch::Closing
        } else if carried <= open * (1.0 + 1e-6) {
            Branch::Opening
        } else {
            Branch::Sticking
        };
    }

    /// The force along the coupler over the last step, positive pulling the vehicles together.
    #[must_use]
    pub fn pull(&self) -> Newtons {
        Newtons::new(-self.force)
    }

    /// The draft gear's closure.
    #[must_use]
    pub fn closure(&self) -> Meters {
        Meters::new(self.closure)
    }

    /// Whether the knuckle has sheared.
    #[must_use]
    pub const fn broken(&self) -> bool {
        self.broken
    }
}
