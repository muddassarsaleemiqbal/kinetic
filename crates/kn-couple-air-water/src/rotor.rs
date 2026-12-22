//! A rotor on a body (`docs/design/air-water-aero.md` §4.1; plan 1.22): `kn-aero-rotor`'s blades and inflow stepped
//! at the motion of the body that carries the hub, their wrench put on the spinning leaf.
//!
//! The spinning assembly is one axisymmetric body hinged to its carrier, which nothing reads (no contact, loop joint
//! or rope; a row only through a point on its axle), so the core leaves its spin out of the step split (§4.1, AERO-12;
//! `kn-articulation`'s `Link::spins_on_its_axis`). Its blades' flap, teeter and inflow are the rotor's own states,
//! which step by themselves in sub-intervals of their own (`kn_aero_rotor::State::step`). The hub's axes ride on the
//! carrier, not on the leaf: they do not turn with the shaft, and the first blade's azimuth is read from the shaft's
//! angle each step, so the drawn blades and the physics' leaf never drift apart.
//!
//! Each step, before the world's: the carrier's motion at the hub, in hub axes, is the rotor's [`Motion`] (its
//! angular acceleration the change of its rate over the last step), the shaft's rate relative to the carrier is its
//! spin, and the wrench the rotor returns is put on the leaf through the hub's centre, its moment as a couple. The
//! air's torque on the shaft thus slows the leaf alone, and the hub's forces and moments reach the carrier through
//! the hinge.
//!
//! A hinged rotor's blades hand the hub no gyroscopic moment. When the carrier pitches at `ω`, a leaf rigid on its shaft
//! needs `ω × N_b I_b Ω` to swing its spin round with it, and takes it from the carrier; blades on flap or teeter
//! hinges take it from the air, by flapping (their equation carries that very term, `kn_aero_rotor`), and hinges pass
//! no moment on. So for [`Hub::Articulated`] and [`Hub::Teetering`] the leaf is given the blades' share as a load of
//! the air's, read at the coming step's middle, where the core reads the leaf's own; a rigid rotor's blades stay a
//! gyroscope.
//!
//! The blades are no bodies, so nothing in the world touches them: [`RotorMount::strike`] sweeps them over the step and
//! trades the blow with what stands in their way, breaking a blade that meets more than it can bend through
//! ([`strike`]).
//!
//! A freewheel ([`freewheel`]) joins an engine's shaft to the rotor's as one row on the two hinges' rates, which
//! reads neither's angle: the engine drives the rotor, and the rotor overruns it once the engine slows or stops.

use kn_aero_rotor::{Controls, Hub, Motion, Rotor, State};
use kn_aero_surface::Wrench;
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, JointId, JointMotion, Pose, RowSide, World};
use kn_units::{Meters, Radians};

use crate::Medium;
use crate::body::apply;

/// A rotor's hub on a body, its shaft a hinge to the spinning leaf.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct RotorMount {
    /// The rotor.
    pub rotor: Rotor,
    /// Its blades and inflow.
    pub state: State,
    /// The body the hub rides on.
    pub carrier: BodyId,
    /// The spinning assembly: one axisymmetric body hinged to the carrier.
    pub leaf: BodyId,
    /// The hinge between them.
    pub shaft: JointId,
    /// The hub's axes in the carrier's: their origin the hub's centre, `z` up the shaft along the hinge's axis (the
    /// way the rotor turns anticlockwise about it), `x` the hub's aft.
    pub hub: Pose,
    /// The first blade's azimuth at the shaft's angle 0.
    pub phase: Radians,
    last_rate: Option<DVec3>,
    last: Wrench,
    ring: f64,
}

impl RotorMount {
    /// `rotor` on `carrier`, its leaf `leaf` on the hinge `shaft`, at rest.
    #[must_use]
    pub fn new(rotor: Rotor, carrier: BodyId, leaf: BodyId, shaft: JointId, hub: Pose, phase: Radians) -> Self {
        let state = State::new(&rotor);
        Self { rotor, state, carrier, leaf, shaft, hub, phase, last_rate: None, last: Wrench::default(), ring: 0.0 }
    }

    /// The wrench put on at the last step, hub axes about the hub's centre.
    #[must_use]
    pub fn last(&self) -> Wrench {
        self.last
    }

    /// How deep it sat in the vortex ring state at the last step, 0 to 1 (`kn_aero_rotor::wake::depth`).
    #[must_use]
    pub const fn ring(&self) -> f64 {
        self.ring
    }

    /// The rotor's motion in `medium`, its hub in the world and its first blade's azimuth, rad; `None` if the carrier or
    /// the shaft is not in the world or the shaft is not a hinge in a tree. The hub's angular acceleration is left 0.
    pub(crate) fn motion(&self, world: &World, medium: &Medium, height: Option<Meters>) -> Option<(Motion, Pose, f64)> {
        let (carrier, (v, w)) = (world.pose(self.carrier)?, world.velocity(self.carrier)?);
        let Some(JointMotion::Turning { angle, rate }) = world.joint_motion(self.shaft) else { return None };
        let hub = carrier.compose(&self.hub);
        let back = hub.rotation.inverse();
        let moving = v + w.cross(hub.position - carrier.position);
        let motion = Motion {
            air: back * (medium.wind - moving),
            rate: back * w,
            acceleration: DVec3::ZERO,
            spin: rate,
            density: medium.density,
            sound: medium.sound,
            height,
        };
        Some((motion, hub, angle.value() + self.phase.value()))
    }

    /// Steps the rotor over the world's coming step at the carrier's motion, with `controls` and the hub `height` above
    /// the ground or water if near it, and puts its wrench and its ice's weight on the leaf. Returns `false`, doing
    /// nothing, if the carrier, the leaf or the shaft is not in the world or the shaft is not a hinge in a tree.
    pub fn load(&mut self, world: &mut World, medium: &Medium, controls: &Controls, height: Option<Meters>) -> bool {
        let Some((mut motion, hub, azimuth)) = self.motion(world, medium, height) else { return false };
        if world.pose(self.leaf).is_none() {
            return false;
        }
        let dt = world.settings().step;
        let turning = motion.rate;
        motion.acceleration = self.last_rate.map_or(DVec3::ZERO, |before| (turning - before) / dt.value());
        self.last_rate = Some(turning);
        self.state.azimuth = Radians::new(azimuth.rem_euclid(core::f64::consts::TAU));
        let wrench = self.state.step(&self.rotor, &motion, controls, dt);
        let hinged = match self.rotor.hub {
            Hub::Rigid => 0.0,
            Hub::Articulated | Hub::Teetering => self.state.inertia(&self.rotor).value(),
        };
        let middle = turning + motion.acceleration * (0.5 * dt.value());
        let precession = middle.cross(DVec3::Z * (hinged * motion.spin.value()));
        let weight = world.settings().gravity * self.state.ice(&self.rotor).value();
        let force = hub.rotation * wrench.force + weight;
        apply(world, self.leaf, hub.position, force, hub.rotation * (wrench.moment + precession));
        self.last = wrench;
        self.ring = self.state.ring(&motion);
        true
    }
}

/// A sprag freewheel from `engine`'s shaft to `rotor`'s, both hinges in one tree turning the same way about the same
/// axis: one row that holds the rotor's rate at least the engine's, pushing only forward on the rotor and back on the
/// engine, at any angle either has turned to (`ExternalKind::OneWay`).
///
/// # Errors
///
/// [`JointError::NotCouplable`] if either is not a joint inside a tree.
pub fn freewheel(world: &mut World, engine: JointId, rotor: JointId) -> Result<ExternalRowId, JointError> {
    let sides = [RowSide::Joint { joint: rotor, j: DVec3::X }, RowSide::Joint { joint: engine, j: -DVec3::X }];
    world.add_external_row(&sides, ExternalKind::OneWay { rate: 0.0 })
}

mod strike;
#[cfg(test)]
mod tests;

pub use strike::{Piece, Strike};
