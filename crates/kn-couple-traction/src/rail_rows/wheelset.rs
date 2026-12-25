//! A wheelset on its axle boxes: its place on the network, its rows and the state its last step left.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, JointId, RowSide, World};
use kn_rail::creep::Adhesion;
use kn_rail::table::ContactTable;
use kn_rail::worn::Worn;
use kn_rail_network::{Cursor, Event, Network, SwitchId};
use kn_units::{Meters, MetersPerSecond, NewtonMeters, Newtons, Watts};

use super::flats::{Ground, Tread};

/// The track a wheelset runs on: the network, the contact table of its wheels' and rails' profiles, and the friction
/// of the rail's head and of its gauge face against the flange.
#[derive(Clone, Copy, Debug)]
pub struct Rails<'a> {
    /// The network the wheelset's cursor runs on.
    pub network: &'a Network,
    /// The rigid contact geometry of the wheel and rail profiles (`kn_rail::table`).
    pub table: &'a ContactTable,
    /// The rail head's friction under the tread (`kn_rail::creep::Railhead::adhesion`), on an edge whose heads the network
    /// keeps no film for.
    pub head: Adhesion,
    /// The friction between the flange and the rail's gauge face where neither carries grease (`Railhead::FlangeDry`).
    pub flange: Adhesion,
}

/// A wheelset body and the hinge it turns on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Axle {
    /// The wheelset: both wheels and their axle, one rigid body, its centre of mass on the axle midway between the
    /// wheels' taping lines.
    pub body: BodyId,
    /// Its hinge on the axle boxes (a bogie frame or a wagon's body), whose coordinate the brake holds.
    pub hinge: JointId,
    /// The axle's line in the body's own frame.
    pub axis: DVec3,
}

impl Axle {
    /// The sides of a couple between the wheelset and `frame`, a bogie's, about the axle as it lies now: what a brake's or a motor's
    /// torque on the wheelset takes hold of. `None` where the world has not both.
    pub(super) fn turned_from(&self, world: &World, frame: BodyId) -> Option<[RowSide; 2]> {
        let (set, _) = (world.pose(self.body)?, world.pose(frame)?);
        let about = set.rotation * self.axis;
        let side = |body, moment| RowSide::Body { body, force: DVec3::ZERO, point: set.position, moment };
        Some([side(self.body, about), side(frame, -about)])
    }
}

/// What one step's solve left a wheel with, for the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct State {
    /// The rail's normal force on the wheel.
    pub load: f64,
    /// The rail's force along and across its tangent plane.
    pub force: [f64; 2],
    /// The contact's elastic tangential deflections, as the solver carried them on.
    pub bend: [f64; 2],
    /// The wheel's slip velocity over the rail along and across, at the end of the step.
    pub slip: [f64; 2],
    /// How deep a derailed wheel has cut into the sleeper it stands on (`derail.rs`).
    #[serde(default)]
    pub cut: f64,
    /// Which sleeper that is.
    #[serde(default)]
    pub sleeper: f64,
    /// What a slide grinds the wheel's tread on (`flats.rs`).
    pub ground: Ground,
    /// The contact point the step's rows acted at, from the axle's centre where the step began.
    pub lever: DVec3,
    /// The rail's normal on the wheel, then the along and across directions of its tangent plane.
    pub frame: [DVec3; 3],
}

/// One place a wheel meets its rail: its normal, along and across rows.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Patch {
    pub rows: [ExternalRowId; 3],
    pub state: State,
}

impl Patch {
    /// The rail's whole force on the wheel at this patch, world.
    pub(super) fn push(&self) -> DVec3 {
        let [n, t, s] = self.state.frame;
        let [along, across] = self.state.force;
        n * self.state.load + t * along + s * across
    }
}

/// One wheel: its tread's patch, then its flange's. Each takes whichever of the wheel's two places of contact is the
/// shallower and the steeper (`kn_rail::table`), so a wheel in two-point contact bears on both.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Wheel {
    pub patches: [Patch; 2],
}

/// A wheelset on a rail network.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wheelset {
    pub(super) axle: Axle,
    /// Its place on the network, kept under its centre.
    pub(super) cursor: Cursor,
    /// The wheel on the track's left (the side its lateral points to), then the right.
    pub(super) wheels: [Wheel; 2],
    /// The brake's bounded row, on the hinge or between the wheelset and what the brake hangs on.
    pub(super) hinge: ExternalRowId,
    /// What the brake hangs on, where that is not the hinge's own.
    #[serde(default)]
    pub(super) frame: Option<BodyId>,
    /// The brake's torque.
    pub(super) brake: f64,
    /// The heat the brake made over the last step, slipping, W.
    #[serde(default)]
    pub(super) heat: f64,
    /// The rolling speed over the last step.
    pub(super) speed: f64,
    /// How far it rolled over the last step, m.
    #[serde(default)]
    pub(super) ran: f64,
    /// The last event its cursor met.
    pub(super) event: Option<Event>,
    /// The row of a check rail on the back of one wheel's flange (`crossing.rs`).
    pub(super) check: ExternalRowId,
    /// Its back-to-back distance, the inside faces of its two wheels apart, m.
    pub(super) back_to_back: f64,
    /// Whether a wheel of it has picked a crossing's nose.
    pub(super) picked: bool,
    /// Whether it has left its rails (`derail.rs`).
    pub(super) derailed: bool,
    /// Each wheel's flats (`flats.rs`).
    #[serde(default)]
    pub(super) treads: [Tread; 2],
    /// What has worn off each wheel's profile (`profile.rs`).
    #[serde(default)]
    pub(super) worn: [Worn; 2],
    /// The switch it ran through against its blades in the last step, not yet damaged (`blades.rs`).
    #[serde(default)]
    pub(super) forced: Option<SwitchId>,
    /// The grease on each wheel's flange, the share of its face it covers (`heads.rs`).
    #[serde(default)]
    pub(super) grease: [f64; 2],
}

/// A normal row that touches nothing.
pub(super) const IDLE_NORMAL: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// A series row that carries nothing.
pub(super) const IDLE_SERIES: ExternalKind =
    ExternalKind::Series { stiffness: 0.0, damping: 0.0, deflection: 0.0, tread: 0.0, drift: 0.0, cap: 0.0 };

impl Wheelset {
    /// A wheelset on `axle` at `cursor`, its rows added to `world`, holding nothing until [`Self::prepare`] finds its
    /// rails.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row (a body not in it, a hinge not a joint of a tree), or an axis that is not a
    /// direction.
    pub fn new(world: &mut World, axle: Axle, cursor: Cursor) -> Result<Self, JointError> {
        let axis = axle.axis.try_normalize().ok_or(JointError::BadExternalRow)?;
        let at = world.pose(axle.body).ok_or(JointError::NoSuchBody)?.position;
        let side = |force: DVec3| RowSide::Body { body: axle.body, force, point: at, moment: DVec3::ZERO };
        let mut patch = || -> Result<Patch, JointError> {
            let normal = world.add_external_row(&[side(DVec3::Y)], IDLE_NORMAL)?;
            let along = world.add_external_row(&[side(DVec3::X)], IDLE_SERIES)?;
            let across = world.add_external_row(&[side(DVec3::Z)], IDLE_SERIES)?;
            if !world.pair_external_rows(along, across) {
                return Err(JointError::BadExternalRow);
            }
            Ok(Patch { rows: [normal, along, across], state: State::default() })
        };
        let wheels = [Wheel { patches: [patch()?, patch()?] }, Wheel { patches: [patch()?, patch()?] }];
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let hinge = world.add_external_row(&[RowSide::Joint { joint: axle.hinge, j: DVec3::X }], held)?;
        let check = world.add_external_row(&[side(DVec3::Z)], IDLE_NORMAL)?;
        Ok(Self {
            axle: Axle { axis, ..axle },
            cursor,
            wheels,
            hinge,
            frame: None,
            brake: 0.0,
            heat: 0.0,
            speed: 0.0,
            ran: 0.0,
            event: None,
            check,
            back_to_back: super::crossing::BACK_TO_BACK,
            picked: false,
            derailed: false,
            treads: [Tread::default(); 2],
            worn: Default::default(),
            forced: None,
            grease: [0.0; 2],
        })
    }

    /// Hangs its brake on `frame`, a bogie's, whose blocks or callipers then take the torque: a sprung wheelset's hinge is in its boxes, which would
    /// only turn round with it. False where a body is gone or the world refused its row.
    pub fn hang_brake(&mut self, world: &mut World, frame: BodyId) -> bool {
        let Some(sides) = self.axle.turned_from(world, frame) else { return false };
        let held = ExternalKind::Bounded { cap: self.brake, slope: 0.0, rate: 0.0 };
        let Ok(row) = world.add_external_row(&sides, held) else { return false };
        let _ = world.remove_external_row(self.hinge);
        (self.hinge, self.frame) = (row, Some(frame));
        true
    }

    /// Sets the brake's torque on the wheelset from the next step on: it holds the wheelset on its hinge up to it, and
    /// slips at it.
    pub fn set_brake(&mut self, torque: NewtonMeters) {
        self.brake = torque.value().abs();
        if !self.brake.is_finite() {
            self.brake = 0.0;
        }
    }

    /// The heat its brake made over the last step: its torque by the wheelset's turn against it ([`crate::Rubbed`]).
    #[must_use]
    pub const fn brake_heat(&self) -> Watts {
        Watts::new(self.heat)
    }

    /// Sets its back-to-back distance, the inside faces of its two wheels apart: 1,360 mm as built for standard
    /// gauge (EN 13260), more or less on a worn or damaged wheelset. A non-finite or non-positive distance is ignored.
    pub fn set_back_to_back(&mut self, distance: Meters) {
        if distance.value().is_finite() && distance.value() > 0.0 {
            self.back_to_back = distance.value();
        }
    }

    /// Its back-to-back distance.
    #[must_use]
    pub fn back_to_back(&self) -> Meters {
        Meters::new(self.back_to_back)
    }

    /// Whether a wheel of it has picked a crossing's nose: crossing a running rail's gap, it was shifted so far
    /// towards it that its flange passed the nose's gauge line, and it is derailed there. It stays set.
    #[must_use]
    pub const fn picked_nose(&self) -> bool {
        self.picked
    }

    /// The axle.
    #[must_use]
    pub const fn axle(&self) -> &Axle {
        &self.axle
    }

    /// Its place on the network.
    #[must_use]
    pub const fn cursor(&self) -> Cursor {
        self.cursor
    }

    /// The last thing its cursor met: a buffer stop, an open end, a split or a run-through switch.
    #[must_use]
    pub const fn event(&self) -> Option<Event> {
        self.event
    }

    /// The rails' normal force on the left and right wheels over the last step, tread and flange together.
    #[must_use]
    pub fn loads(&self) -> [Newtons; 2] {
        self.wheels.map(|w| Newtons::new(w.patches.iter().map(|p| p.state.load).sum()))
    }

    /// The rails' force on each wheel's tread along and across the rail over the last step.
    #[must_use]
    pub fn forces(&self) -> [[Newtons; 2]; 2] {
        self.wheels.map(|w| w.patches.first().map_or([0.0; 2], |p| p.state.force).map(Newtons::new))
    }

    /// The rails' whole force on each wheel over the last step, tread and flange together, world; with the track's
    /// lateral and up it gives each wheel's `Y` and `Q`.
    #[must_use]
    pub fn pushes(&self) -> [DVec3; 2] {
        self.wheels.map(|w| w.patches.iter().map(Patch::push).sum())
    }

    /// The rails' whole force on each wheel's flange over the last step, world: nothing where the flange stands clear.
    #[must_use]
    pub fn flange_pushes(&self) -> [DVec3; 2] {
        self.wheels.map(|w| w.patches.get(1).map_or(DVec3::ZERO, Patch::push))
    }

    /// The rail's normal on each wheel's flange over the last step, world: nothing where the flange stands clear.
    #[must_use]
    pub fn flange_normals(&self) -> [DVec3; 2] {
        self.wheels.map(|w| w.patches.get(1).map_or(DVec3::ZERO, |p| p.state.frame[0]))
    }

    /// The rails' normal force on each wheel's flange over the last step.
    #[must_use]
    pub fn flange_loads(&self) -> [Newtons; 2] {
        self.wheels.map(|w| Newtons::new(w.patches.get(1).map_or(0.0, |p| p.state.load)))
    }

    /// Each wheel's tread's slip velocity over its rail, along and across, at the end of the last step.
    #[must_use]
    pub fn slips(&self) -> [[MetersPerSecond; 2]; 2] {
        self.wheels.map(|w| w.patches.first().map_or([0.0; 2], |p| p.state.slip).map(MetersPerSecond::new))
    }

    /// Each wheel's flange's slip velocity over its rail's gauge face, along and across, at the end of the last step:
    /// nothing where the flange stands clear.
    #[must_use]
    pub fn flange_slips(&self) -> [[MetersPerSecond; 2]; 2] {
        self.wheels.map(|w| w.patches.get(1).map_or([0.0; 2], |p| p.state.slip).map(MetersPerSecond::new))
    }

    /// The rolling speed over the last step: the centre's speed along the track.
    #[must_use]
    pub const fn speed(&self) -> MetersPerSecond {
        MetersPerSecond::new(self.speed)
    }
}
