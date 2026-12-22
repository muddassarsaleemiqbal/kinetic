//! A tyre on a wheel: its size, its rows and the state its last step left.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, JointId, RowSide, World};
use kn_tyre::relax::{CarcassStiffness, Transport};
use kn_tyre::size::Generated;
use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals, Watts};

use super::life::Life;

/// The carcass temperature the rolling resistance is read at on a tyre with no life of its own: 50 °C, the
/// temperature its coefficient is quoted at (`kn_tyre::load::RollingResistance`).
const WARM: f64 = 323.15;

/// What one step's solve left a tyre with, for the next.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct State {
    /// The along and across rows' carcass deflections, as the solver carried them on (each row's own sign).
    pub bend: [f64; 2],
    /// The along and across forces on the wheel, newtons.
    pub force: [f64; 2],
    /// The turn row's carcass twist, radians, as the solver carried it on, and its torque about the road's normal on
    /// the wheel, N·m.
    pub twist: f64,
    pub turn: f64,
    /// The stretch of ground the patch has touched (`kn_tyre::relax::transport`).
    pub transport: Transport,
    /// The patch's rolling radius: where the rows act below the centre, zero before the tyre first touches.
    ///
    /// The forward speed over the spin at no slip is the effective rolling radius `r_e` (Pacejka, *Tire and Vehicle
    /// Dynamics*, 3rd ed., 2012), and it shrinks with the load (`kn_tyre::patch::rolling_radius`). Read afresh each
    /// step, a radius that changes with the load is not a state of the patch: a braked car rocked on a slope turned
    /// its locked wheels forward at one load and back at another and walked uphill, 5 mm a minute
    /// (`docs/decisions.md` §283). A patch that does not roll cannot move its hub but by its own deflection, so the
    /// radius belongs to the tread in the patch: it follows `r_e` only as the gated transport brings fresh tread in, a
    /// share `V_r h / 2a` a step (`kn_tyre::relax::transport`), as the carcass's relaxation does.
    pub radius: f64,
    /// The contact point's slip speed over the road.
    pub slip: f64,
    /// The contact point's slip velocity along the heading, positive forward: the ground's speed past the patch is
    /// the rolling speed plus it.
    pub ahead: f64,
    /// The normal force on the wheel.
    pub load: f64,
    /// The part of it the carcass's spring carries, its damper's taken out: what its deflection answers to.
    pub spring: f64,
    /// The carcass's radial damper this step, N·s/m (`kn_tyre::size::Class::radial_damping_ratio`).
    pub damper: f64,
    /// The heat the brake made over the step, watts: its torque times the hub's turning rate against it.
    pub heat: f64,
    /// Whether what it stands on shears before its rubber does (soil), and how that ground wears its tread over asphalt
    /// (`super::life`).
    pub soft: bool,
    pub abrasive: f64,
    /// Whether the tyre touched its road this step.
    pub touching: bool,
}

/// A pneumatic tyre on a wheel body, the wheel's centre at the body's origin.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tyre {
    pub(super) wheel: BodyId,
    /// The spin axis in the wheel's frame, a unit vector.
    pub(super) axle: DVec3,
    pub(super) size: Generated,
    /// The gauge pressure.
    pub(super) pressure: f64,
    pub(super) stiffness: CarcassStiffness,
    /// Normal, along, across, rolling resistance, brake and turn.
    pub(super) rows: [ExternalRowId; 6],
    /// The brake's torque.
    pub(super) brake: f64,
    /// The carcass's temperature.
    pub(super) carcass: Kelvin,
    pub(super) state: State,
    /// Its air, heat and tread, where it has its own ([`Tyre::live`]).
    pub(super) life: Option<Life>,
}

/// A normal row that touches nothing: no force either way.
pub(super) const IDLE_NORMAL: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// A series row that carries nothing.
pub(super) const IDLE_SERIES: ExternalKind =
    ExternalKind::Series { stiffness: 0.0, damping: 0.0, deflection: 0.0, tread: 0.0, drift: 0.0, cap: 0.0 };

impl Tyre {
    /// A tyre of `size` at gauge pressure `pressure` on `wheel`, which spins about `axle` (its own frame) on the hinge
    /// `hub`. Its rows are added to `world`, holding nothing until [`Self::prepare`] finds its road.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row: a wheel not in it, a hub not a joint of a tree, or an axle that is not a
    /// direction.
    pub fn new(
        world: &mut World,
        (wheel, hub): (BodyId, JointId),
        axle: DVec3,
        size: Generated,
        pressure: Pascals,
    ) -> Result<Self, JointError> {
        let axle = axle.try_normalize().ok_or(JointError::BadExternalRow)?;
        let pose = world.pose(wheel).ok_or(JointError::NoSuchBody)?;
        let side = |force: DVec3| RowSide::Body { body: wheel, force, point: pose.position, moment: DVec3::ZERO };
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let normal = world.add_external_row(&[side(DVec3::Y)], IDLE_NORMAL)?;
        let along = world.add_external_row(&[side(DVec3::X)], IDLE_SERIES)?;
        let across = world.add_external_row(&[side(DVec3::Z)], IDLE_SERIES)?;
        let spin =
            RowSide::Body { body: wheel, force: DVec3::ZERO, point: pose.position, moment: pose.rotation * axle };
        let rolling = world.add_external_row(&[spin], held)?;
        let brake = world.add_external_row(&[RowSide::Joint { joint: hub, j: DVec3::X }], held)?;
        let twist = RowSide::Body { body: wheel, force: DVec3::ZERO, point: pose.position, moment: DVec3::Y };
        let turn = world.add_external_row(&[twist], IDLE_SERIES)?;
        if !world.pair_external_rows(along, across) {
            return Err(JointError::BadExternalRow);
        }
        Ok(Self {
            wheel,
            axle,
            size,
            pressure: pressure.value(),
            stiffness: size.carcass(),
            rows: [normal, along, across, rolling, brake, turn],
            brake: 0.0,
            carcass: Kelvin::new(WARM).unwrap_or(Kelvin::STANDARD_AMBIENT),
            state: State::default(),
            life: None,
        })
    }

    /// Sets the brake's torque from the next step on: it holds the wheel on its hub up to it, and slips at it.
    pub fn set_brake(&mut self, torque: NewtonMeters) {
        self.brake = torque.value().abs();
        if !self.brake.is_finite() {
            self.brake = 0.0;
        }
    }

    /// Sets the carcass's temperature, which the rolling resistance follows, on a tyre with no life of its own.
    pub fn set_carcass_temperature(&mut self, temperature: Kelvin) {
        self.carcass = temperature;
    }

    /// The wheel.
    #[must_use]
    pub const fn wheel(&self) -> BodyId {
        self.wheel
    }

    /// Its size.
    #[must_use]
    pub const fn size(&self) -> &Generated {
        &self.size
    }

    /// Renumbers its wheel and rows, its world taken into another ([`World::absorb`]).
    pub fn renumber(&mut self, ids: &kn_physics::Absorbed) {
        self.wheel = ids.body(self.wheel);
        self.rows = self.rows.map(|r| ids.external_row(r));
    }

    /// Whether it touched its road over the last step.
    #[must_use]
    pub const fn touching(&self) -> bool {
        self.state.touching
    }

    /// The road's normal force on the wheel over the last step.
    #[must_use]
    pub const fn load(&self) -> Newtons {
        Newtons::new(self.state.load)
    }

    /// The road's force on the wheel along and across its heading over the last step.
    #[must_use]
    pub const fn force(&self) -> [Newtons; 2] {
        [Newtons::new(self.state.force[0]), Newtons::new(self.state.force[1])]
    }

    /// The heat the brake made over the last step, slipping: `|τ ω|` (`BrakeHeat`).
    #[must_use]
    pub const fn brake_heat(&self) -> Watts {
        Watts::new(self.state.heat)
    }

    /// The contact point's slip speed over the road over the last step.
    #[must_use]
    pub const fn slip_speed(&self) -> MetersPerSecond {
        MetersPerSecond::new(self.state.slip)
    }

    /// The road's torque on the wheel about its normal over the last step: the tread's twist, up to the bore torque.
    #[must_use]
    pub const fn turn_torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.state.turn)
    }

    /// The carcass's deflections along and across, as the road's force bends it.
    #[must_use]
    pub const fn deflection(&self) -> [Meters; 2] {
        [Meters::new(self.state.bend[0]), Meters::new(self.state.bend[1])]
    }
}
