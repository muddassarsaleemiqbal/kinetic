//! A wheelset on its axle boxes: its place on the network, its rows and the state its last step left.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, JointId, RowSide, World};
use kn_rail::creep::Adhesion;
use kn_rail::table::ContactTable;
use kn_rail_network::{Cursor, Event, Network};
use kn_units::{MetersPerSecond, NewtonMeters, Newtons};

/// The track a wheelset runs on: the network, the contact table of its wheels' and rails' profiles, and the rail
/// head's friction.
#[derive(Clone, Copy, Debug)]
pub struct Rails<'a> {
    /// The network the wheelset's cursor runs on.
    pub network: &'a Network,
    /// The rigid contact geometry of the wheel and rail profiles (`kn_rail::table`).
    pub table: &'a ContactTable,
    /// The rail head's friction (`kn_rail::creep::Railhead::adhesion`).
    pub head: Adhesion,
}

/// A wheelset body and the hinge it turns on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axle {
    /// The wheelset: both wheels and their axle, one rigid body, its centre of mass on the axle midway between the
    /// wheels' taping lines.
    pub body: BodyId,
    /// Its hinge on the axle boxes (a bogie frame or a wagon's body), whose coordinate the brake holds.
    pub hinge: JointId,
    /// The axle's line in the body's own frame.
    pub axis: DVec3,
}

/// What one step's solve left a wheel with, for the next.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct State {
    /// The rail's normal force on the wheel.
    pub load: f64,
    /// The rail's force along and across its tangent plane.
    pub force: [f64; 2],
    /// The contact's elastic tangential deflections, as the solver carried them on.
    pub bend: [f64; 2],
    /// The wheel's slip velocity over the rail along and across, at the end of the step.
    pub slip: [f64; 2],
    /// The contact point the step's rows acted at.
    pub point: DVec3,
    /// The along and across directions of its tangent plane.
    pub dirs: [DVec3; 2],
}

/// One wheel: its normal, along and across rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Wheel {
    pub rows: [ExternalRowId; 3],
    pub state: State,
}

/// A wheelset on a rail network.
#[derive(Clone, Debug, PartialEq)]
pub struct Wheelset {
    pub(super) axle: Axle,
    /// Its place on the network, kept under its centre.
    pub(super) cursor: Cursor,
    /// The wheel on the track's left (the side its lateral points to), then the right.
    pub(super) wheels: [Wheel; 2],
    /// The hinge's bounded row: the brake.
    pub(super) hinge: ExternalRowId,
    /// The brake's torque.
    pub(super) brake: f64,
    /// The rolling speed over the last step.
    pub(super) speed: f64,
    /// The last event its cursor met.
    pub(super) event: Option<Event>,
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
        let mut wheel = || -> Result<Wheel, JointError> {
            let normal = world.add_external_row(&[side(DVec3::Y)], IDLE_NORMAL)?;
            let along = world.add_external_row(&[side(DVec3::X)], IDLE_SERIES)?;
            let across = world.add_external_row(&[side(DVec3::Z)], IDLE_SERIES)?;
            if !world.pair_external_rows(along, across) {
                return Err(JointError::BadExternalRow);
            }
            Ok(Wheel { rows: [normal, along, across], state: State::default() })
        };
        let wheels = [wheel()?, wheel()?];
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let hinge = world.add_external_row(&[RowSide::Joint { joint: axle.hinge, j: DVec3::X }], held)?;
        Ok(Self { axle: Axle { axis, ..axle }, cursor, wheels, hinge, brake: 0.0, speed: 0.0, event: None })
    }

    /// Sets the brake's torque on the wheelset from the next step on: it holds the wheelset on its hinge up to it, and
    /// slips at it.
    pub fn set_brake(&mut self, torque: NewtonMeters) {
        self.brake = torque.value().abs();
        if !self.brake.is_finite() {
            self.brake = 0.0;
        }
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

    /// The rails' normal force on the left and right wheels over the last step.
    #[must_use]
    pub fn loads(&self) -> [Newtons; 2] {
        self.wheels.map(|w| Newtons::new(w.state.load))
    }

    /// The rails' force on each wheel along and across the rail over the last step.
    #[must_use]
    pub fn forces(&self) -> [[Newtons; 2]; 2] {
        self.wheels.map(|w| w.state.force.map(Newtons::new))
    }

    /// Each wheel's slip velocity over its rail, along and across, at the end of the last step.
    #[must_use]
    pub fn slips(&self) -> [[MetersPerSecond; 2]; 2] {
        self.wheels.map(|w| w.state.slip.map(MetersPerSecond::new))
    }

    /// The rolling speed over the last step: the centre's speed along the track.
    #[must_use]
    pub const fn speed(&self) -> MetersPerSecond {
        MetersPerSecond::new(self.speed)
    }
}
