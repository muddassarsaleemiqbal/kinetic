//! A tyre on a wheel: its size, its rows and the state its last step left.

use kn_math::DVec3;
use kn_physics::{BodyId, Burden, ExternalKind, ExternalRowId, JointError, JointId, RowSide, World};
use kn_tyre::load::{Alignment, Camber};
use kn_tyre::relax::{CarcassStiffness, Transport};
use kn_tyre::size::Generated;
use kn_tyre::soft::Mud;
use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Newtons, Pascals, Radians, Watts};

use super::life::Life;
use super::rim::Rim;
use crate::decks::Sides;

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
    /// How far behind the patch's middle, the way it rolls, the sideways force comes in (`super::prepare`'s `arms`): the
    /// tread that slips most is the tread that has been in the patch longest, so it is built up as the patch rolls.
    #[serde(default)]
    pub trail: f64,
    /// How much more of its load its tread's half toward `across` carries than the other, over the whole.
    #[serde(default)]
    pub lopsided: f64,
    /// The contact point's slip speed over the road.
    pub slip: f64,
    /// The contact point's slip velocity along the heading, positive forward: the ground's speed past the patch is
    /// the rolling speed plus it.
    pub ahead: f64,
    /// The most its bead passes along the road before the rim turns in it, where that is less than the road's own grip,
    /// newtons: nothing where the tread slides first (`super::life`).
    #[serde(default)]
    pub bead: Option<f64>,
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
    /// Whether the tyre touched its road this step, and the way toward it from the wheel's centre, in the wheel's frame.
    pub touching: bool,
    #[serde(default)]
    pub down: DVec3,
    /// How far its wheel was turned since the step at no rate ([`Tyre::turned`]), a rotation vector in the world.
    #[serde(default)]
    pub turned: DVec3,
}

/// A pneumatic tyre on a wheel body, the wheel's centre at the body's origin.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tyre {
    pub(super) wheel: BodyId,
    /// The spin axis in the wheel's frame, a unit vector.
    pub(super) axle: DVec3,
    pub(super) size: Generated,
    /// The deck its rows push back on (`crate::decks`), `None` on the ground.
    #[serde(default)]
    pub(super) on: Option<BodyId>,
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
    /// What it steers by as it was built and has worn ([`Tyre::set_alignment`]).
    #[serde(default)]
    pub(super) alignment: Alignment,
    /// Its rim's dents (`super::rim`).
    #[serde(default)]
    pub(super) rim: Rim,
    /// The mud packed between its lugs; a [`super::GroundTyre`] packs it.
    #[serde(default)]
    pub(super) mud: Mud,
    /// How it leans on its hub ([`Tyre::set_lean`]).
    #[serde(default)]
    pub(super) lean: DVec3,
    /// Its air, heat and tread, where it has its own ([`Tyre::live`]).
    pub(super) life: Option<Life>,
}

/// A normal row that touches nothing: no force either way.
pub(super) const IDLE_NORMAL: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// A series row that carries nothing.
pub(super) const IDLE_SERIES: ExternalKind =
    ExternalKind::Series { stiffness: 0.0, damping: 0.0, deflection: 0.0, tread: 0.0, drift: 0.0, cap: 0.0 };

/// The rows a tyre's road acts through on `wheel`, whose axle lies along `axle` (world), and back on deck `on`, holding
/// nothing yet: normal, along, across, rolling resistance and turn.
fn road_rows(
    world: &mut World,
    (wheel, axle): (BodyId, DVec3),
    on: Option<BodyId>,
) -> Result<[ExternalRowId; 5], JointError> {
    let point = world.pose(wheel).ok_or(JointError::NoSuchBody)?.position;
    let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
    let mut row = |force: DVec3, moment: DVec3, kind: ExternalKind| {
        let own = RowSide::Body { body: wheel, force, point, moment };
        world.add_external_row(Sides::new((own, None), on, (force, point, moment)).all(), kind)
    };
    let normal = row(DVec3::Y, DVec3::ZERO, IDLE_NORMAL)?;
    let along = row(DVec3::X, DVec3::ZERO, IDLE_SERIES)?;
    let across = row(DVec3::Z, DVec3::ZERO, IDLE_SERIES)?;
    let rolling = row(DVec3::ZERO, axle, held)?;
    let turn = row(DVec3::ZERO, DVec3::Y, IDLE_SERIES)?;
    if world.pair_external_rows(along, across) {
        Ok([normal, along, across, rolling, turn])
    } else {
        Err(JointError::BadExternalRow)
    }
}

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
        let held = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let brake = world.add_external_row(&[RowSide::Joint { joint: hub, j: DVec3::X }], held)?;
        let [normal, along, across, rolling, turn] = road_rows(world, (wheel, pose.rotation * axle), None)?;
        Ok(Self {
            wheel,
            axle,
            size,
            on: None,
            pressure: pressure.value(),
            stiffness: size.carcass(),
            rows: [normal, along, across, rolling, brake, turn],
            brake: 0.0,
            carcass: Kelvin::new(WARM).unwrap_or(Kelvin::STANDARD_AMBIENT),
            state: State::default(),
            alignment: Alignment::default(),
            rim: Rim::default(),
            mud: Mud::default(),
            lean: DVec3::ZERO,
            life: None,
        })
    }

    /// Puts its road's rows on deck `on` or, with none, on the ground alone, where they are not there already. The wheel's
    /// own shape and the deck's leave each other alone meanwhile. False if the world refused a row.
    pub(super) fn stand_on(&mut self, world: &mut impl Burden, on: Option<BodyId>) -> bool {
        let [normal, along, across, rolling, brake, turn] = self.rows;
        // A deck taken out of the world took the rows on it along.
        if on == self.on && (on.is_none() || world.world().external_row_rate(normal).is_some()) {
            return true;
        }
        let Some(world) = world.whole() else { return false };
        let Some(pose) = world.pose(self.wheel) else { return false };
        for row in [normal, along, across, rolling, turn] {
            world.remove_external_row(row);
        }
        for (deck, held) in [(self.on, false), (on, true)] {
            if let Some(deck) = deck {
                if held { world.ignore_contacts(self.wheel, deck) } else { world.allow_contacts(self.wheel, deck) }
            }
        }
        self.on = on;
        let Ok([normal, along, across, rolling, turn]) = road_rows(world, (self.wheel, pose.rotation * self.axle), on)
        else {
            return false;
        };
        self.rows = [normal, along, across, rolling, brake, turn];
        true
    }

    /// The deck it stands over, `None` over the ground.
    #[must_use]
    pub const fn deck(&self) -> Option<BodyId> {
        self.on
    }

    /// Gives the tyre a pull of its own from the next step on: the ply-steer its belt's outermost cords give it, which
    /// changes sides as it rolls backward, and the conicity of a belt laid off its middle or a tread worn to one side,
    /// which does not. Each is a slip angle it pushes by with none, positive the way its axle points, the
    /// right of a wheel rolling forward (`tyres.md` §2.5). A tyre has none until it is given some.
    pub fn set_alignment(&mut self, alignment: Alignment) {
        self.alignment = alignment;
    }

    /// The tread's own lateral slip velocity as it rolls at `speed`, forward or not, leaning by the sine `camber`: its
    /// camber thrust, that of the cone it has worn to and its own pull, carried as the tread rolls (`kn_tyre::load`).
    pub(super) fn own_slip(&self, speed: f64, forward: bool, camber: f64) -> f64 {
        let cone = self.life.as_ref().map_or(0.0, |l| l.cone(self.size.tread));
        let lean = Radians::new(libm::asin(camber.clamp(-1.0, 1.0)) + cone);
        speed * self.alignment.with_camber(&Camber::of(self.size.construction), lean, forward).y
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

    /// Leans it on its hub by `lean`, radians toward the axle's end at the rim it points to, in the wheel's own frame: a
    /// wheel loose on its studs or its bearing, which wobbles as it turns. Nothing for one that runs true.
    pub fn set_lean(&mut self, lean: DVec3) {
        self.lean = if lean.is_finite() { lean } else { DVec3::ZERO };
    }

    /// Tells it that its wheel was turned by `by`, a rotation vector in the world, between two steps and at no rate, as what
    /// stands in for a steering linkage far away turns it: its tread, which stays on the road, is twisted by that much.
    pub fn turned(&mut self, by: DVec3) {
        if self.state.touching && by.is_finite() {
            self.state.turned += by;
        }
    }

    /// The wheel.
    #[must_use]
    pub const fn wheel(&self) -> BodyId {
        self.wheel
    }

    /// The mud packed between its lugs.
    #[must_use]
    pub const fn mud(&self) -> &Mud {
        &self.mud
    }

    /// Its size.
    #[must_use]
    pub const fn size(&self) -> &Generated {
        &self.size
    }

    /// Renumbers its wheel and rows, its world taken into another ([`World::absorb`]).
    pub fn renumber(&mut self, ids: &kn_physics::Absorbed) {
        self.wheel = ids.body(self.wheel);
        self.on = self.on.map(|b| ids.body(b));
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
