//! A freight bogie's frame on its axle boxes ([`kn_suspension::axlebox`]).
//!
//! A wheelset's two boxes are one body that its axle turns in, a beam between them, and each box is sprung to the frame apart, at the
//! box's own centre: its coils up and across, its horn along, each a compliant row that carries its law's force where it
//! stands, and its faces' friction up and across as two series rows sharing one circle of what the load allows. The frame's
//! own axes are the bogie's: `x` along it, `y` up and `z` across.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, Pose, RowSide, World};
use kn_suspension::axlebox::AxleBox;
use kn_units::{Meters, Newtons};

use super::{IDLE, about, point};
use crate::coupler_rows::Hitch;

/// How far its rubbing faces and the link behind them give before they slip, as a rate, N/m, and what little damps that,
/// N·s/m: Lenoir's link is all but rigid.
const RUBS: (f64, f64) = (2.0e7, 2.0e4);
/// What damps its horn and its coils' own steel, N·s/m, along and across: an estimate of a few hundredths of critical.
const STEEL: (f64, f64) = (1.0e5, 1.0e4);
/// How far past its springs' solid height a frame comes down on a wheelset whose journal has broken off in the box, m: the box's housing,
/// its bearing in it, no longer stands between them (an estimate from a 0.3 m box's size).
const CLEAR: f64 = 0.15;
/// A box that has moved less than this since its rows were set, m, at less than this, m/s, leaves them as they are, so that
/// a standing wagon may fall asleep on its springs.
const STILL: (f64, f64) = (1e-6, 1e-4);

/// One axle box sprung to its bogie's frame.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Boxed {
    /// Its springs.
    pub springs: AxleBox,
    frame: Hitch,
    centre: Hitch,
    /// Its springs' rows up, along and across, and its faces' up and across.
    rows: [ExternalRowId; 5],
    /// Where it stood and how fast it went as its rows were last set.
    set: Option<(DVec3, DVec3)>,
    /// Whether the axle has broken off in it.
    #[serde(default)]
    gone: bool,
}

/// Where a box is from its place with its springs free, in the frame's own axes, how fast it goes there, and those axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Stands {
    pub at: DVec3,
    pub rate: DVec3,
    pub axes: [DVec3; 3],
    pub point: DVec3,
}

impl Boxed {
    /// `springs` between the frame, where the box's centre stands with nothing on them, and the box's `centre`.
    ///
    /// # Errors
    ///
    /// Those of [`World::add_external_row`] and [`World::pair_external_rows`], and [`JointError::NoSuchBody`] for a body that
    /// is gone.
    pub fn new(world: &mut World, frame: Hitch, centre: Hitch, springs: AxleBox) -> Result<Self, JointError> {
        let stands = stands(world, frame, centre).ok_or(JointError::NoSuchBody)?;
        let [along, up, across] = stands.axes.map(|a| sides([frame.body, centre.body], a, stands.point));
        let slack = rub(0.0, 0.0);
        let rows = [
            world.add_external_row(&up, IDLE)?,
            world.add_external_row(&along, IDLE)?,
            world.add_external_row(&across, IDLE)?,
            world.add_external_row(&up, slack)?,
            world.add_external_row(&across, slack)?,
        ];
        let [.., one, two] = rows;
        if !world.pair_external_rows(one, two) {
            return Err(JointError::BadExternalRow);
        }
        Ok(Self { springs, frame, centre, rows, set: None, gone: false })
    }

    /// Sets it for a coming step. False where a body is gone or the world refused a row.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let Some(s) = stands(world, self.frame, self.centre) else { return false };
        if self.gone {
            return self.prepare_gone(world, &s);
        }
        let still = |(at, rate): (DVec3, DVec3)| (s.at - at).length() < STILL.0 && (s.rate - rate).length() < STILL.1;
        if self.set.is_some_and(still) {
            return true;
        }
        self.set = Some((s.at, s.rate));
        // A box pressed up into its frame is a frame come down on its box, so each row's own rate is the box's turned round.
        let pressed = Meters::new(s.at.y);
        let coils = self.springs.up(pressed);
        let aside = self.springs.across(Meters::new(s.at.z), pressed);
        let horn = self.springs.along.value();
        let cap = self.springs.rubs(Newtons::new(coils.force)).value();
        let [up, along, across, one, two] = self.rows;
        let slid = |row| world.external_row_position(row).unwrap_or(0.0);
        let kinds = [
            (up, 1, about(coils.force, (coils.stiffness, STEEL.1), -s.rate.y)),
            (along, 0, about(horn * s.at.x, (horn, STEEL.0), -s.rate.x)),
            (across, 2, about(aside.force, (aside.stiffness, STEEL.1), -s.rate.z)),
            (one, 1, rub(slid(one), cap)),
            (two, 2, rub(slid(two), cap)),
        ];
        kinds.into_iter().all(|(row, axis, kind)| {
            let Some(axis) = s.axes.get(axis) else { return false };
            let sides = sides([self.frame.body, self.centre.body], *axis, s.point);
            world.set_external_row_sides(row, &sides) && world.set_external_row(row, kind)
        })
    }

    /// Breaks the axle off in it: the frame's corner has nothing under it from the next step on, until the axle's stump meets the frame.
    pub const fn break_off(&mut self) {
        self.gone = true;
    }

    /// Whether the axle has broken off in it.
    #[must_use]
    pub const fn broken_off(&self) -> bool {
        self.gone
    }

    /// Where it is in the world: on its axle, or hanging in the frame once that has broken off in it.
    #[must_use]
    pub fn place(&self, world: &World) -> Option<Pose> {
        let on = if self.gone { self.frame } else { self.centre };
        let pose = world.pose(on.body)?;
        Some(Pose { position: pose.transform_point(on.point), rotation: pose.rotation })
    }

    /// Where the frame holds it, its springs free.
    pub(crate) const fn held(&self) -> Hitch {
        self.frame
    }

    /// The axle's stump under the frame's corner, once it has come up to it.
    fn prepare_gone(&mut self, world: &mut World, s: &Stands) -> bool {
        self.set = Some((s.at, s.rate));
        let met = s.at.y - self.springs.solid.value() - CLEAR;
        let [up, rest @ ..] = self.rows;
        let [_, along, _] = s.axes;
        let sides = sides([self.frame.body, self.centre.body], along, s.point);
        let stop = ExternalKind::Compliant {
            stiffness: self.springs.horn.value(),
            damping: if met > 0.0 { STEEL.0 } else { 0.0 },
            position: -met,
            least: 0.0,
            most: f64::INFINITY,
        };
        let [ahead, across, one, two] = rest;
        world.set_external_row_sides(up, &sides)
            && world.set_external_row(up, stop)
            && [ahead, across].into_iter().all(|r| world.set_external_row(r, IDLE))
            && [one, two].into_iter().all(|r| world.set_external_row(r, rub(0.0, 0.0)))
    }

    /// How far its springs are pressed, as last set.
    #[must_use]
    pub fn pressed(&self) -> Meters {
        Meters::new(self.set.map_or(0.0, |(at, _)| at.y))
    }

    /// How far across from its middle it stands, as last set.
    #[must_use]
    pub fn aside(&self) -> Meters {
        Meters::new(self.set.map_or(0.0, |(at, _)| at.z))
    }

    /// What it carried over the last step, its springs' push and its faces' friction.
    #[must_use]
    pub fn load(&self, world: &World) -> Newtons {
        let [up, _, _, rubbed, _] = self.rows;
        Newtons::new([up, rubbed].into_iter().filter_map(|r| world.external_row_force(r)).sum())
    }
}

/// Friction that has `slid` its faces' give and holds up to `cap`.
const fn rub(slid: f64, cap: f64) -> ExternalKind {
    let (stiffness, damping) = RUBS;
    ExternalKind::Series { stiffness, damping, deflection: slid, tread: 0.0, drift: 0.0, cap }
}

/// A push of the frame along `axis` and of the box back, at one point.
pub(super) fn sides([frame, centre]: [BodyId; 2], axis: DVec3, point: DVec3) -> [RowSide; 2] {
    [
        RowSide::Body { body: frame, force: axis, point, moment: DVec3::ZERO },
        RowSide::Body { body: centre, force: -axis, point, moment: DVec3::ZERO },
    ]
}

/// Where `centre` stands under `frame`.
pub(super) fn stands(world: &World, frame: Hitch, centre: Hitch) -> Option<Stands> {
    let pose = world.pose(frame.body)?;
    let (at, v) = point(world, centre)?;
    let (velocity, spin) = world.velocity(frame.body)?;
    let over = v - velocity - spin.cross(at - pose.position);
    let axes = [DVec3::X, DVec3::Y, DVec3::Z].map(|a| pose.rotation * a);
    let own = |w: DVec3| pose.rotation.inverse() * w;
    Some(Stands { at: own(at - pose.position) - frame.point, rate: own(over), axes, point: at })
}
