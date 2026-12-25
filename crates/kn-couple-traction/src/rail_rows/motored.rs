//! A traction motor geared to a wheelset (`rail.md` §7), and what keeps a locomotive's wheels from running away
//! (`rail.md` §3.1).
//!
//! The motor is any of an electrical network's with a shaft: nose-hung on the axle, it turns `ratio` times for each turn
//! of the wheelset and `ratio` times as hard. Its torque goes on the wheelset's own hinge with its fall in speed, so the
//! world solves it in its substeps as it does every motor on a joint. A sprung wheelset's hinge is in its loose axle boxes, which
//! would only spin: there the motor's nose hangs on the bogie's frame ([`Motored::nose`]), which takes the torque back.
//!
//! A wheel that slips past the creep where its rail gives the most finds less the faster it turns, and a motor that is
//! only fed runs it up until its rim screams ([`kn_rail::creep`]). [`SlipControl`] watches each axle against its radar's
//! ground speed, or with none against its slowest axle, and against how fast a train can gather speed at all; it gives an
//! axle that breaks away less, then lets it have its share back. With no radar it can't see all its axles slip together.

use kn_net_core::{Element, Handle, Network as Circuits, PortDrive, PortMotion};
use kn_physics::{BodyId, Drive, ExternalKind, ExternalRowId, JointMotion, World};
use kn_units::{
    KilogramMetersSquared, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Radians, RadiansPerSecond,
    Seconds,
};

use super::wheelset::Wheelset;

/// A motor `M` of an electrical network geared to one wheelset.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Motored<M> {
    motor: Handle<M>,
    /// The motor's turns for each of the wheelset's, negative where it turns the other way.
    ratio: f64,
    /// The share of its work the gear passes on.
    passes: f64,
    /// Where the hinge stood as the step began.
    at: f64,
    /// The frame its nose hangs on and the row of its torque between the wheelset and that, where the hinge's own body cannot take it.
    #[serde(default)]
    nose: Option<(BodyId, ExternalRowId)>,
}

/// A torque's row turns towards a rate no wheel reaches, rad/s, with no more than the torque.
const PAST: f64 = 1e6;
/// How fast a wheelset turns before its gear's teeth rub with their whole friction, rad/s: a few centimetres a second at its rim.
const MESHES: f64 = 0.1;
/// The least a gear passes on.
const LEAST: f64 = 0.05;

impl<M: Element<f64>> Motored<M> {
    /// `motor` geared `ratio` to one, the gear passing on `passes` of its work.
    #[must_use]
    pub const fn new(motor: Handle<M>, ratio: f64, passes: f64) -> Self {
        Self { motor, ratio, passes, at: 0.0, nose: None }
    }

    /// Hangs the motor's `rotor` on `set`'s axle: turning with it `ratio` times as fast, it is `ratio²` times its own moment of
    /// inertia to the wheelset. Once, as the locomotive is built; false where the world has no such wheelset.
    pub fn hang(&self, world: &mut World, set: &Wheelset, rotor: KilogramMetersSquared) -> bool {
        let Some(mut mass) = world.mass(set.axle.body) else { return false };
        let adds = rotor.value() * self.ratio * self.ratio;
        for (inertia, along) in mass.inertia.iter_mut().zip(set.axle.axis.to_array()) {
            *inertia = KilogramMetersSquared::new(inertia.value() + adds * along * along);
        }
        world.set_mass(set.axle.body, mass)
    }

    /// Hangs its nose on `frame`, a bogie's. Once, as the locomotive is built; false where the world has not both or refused the row.
    pub fn nose(&mut self, world: &mut World, set: &Wheelset, frame: BodyId) -> bool {
        let Some(sides) = set.axle.turned_from(world, frame) else { return false };
        let still = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        self.nose = world.add_external_row(&sides, still).ok().map(|row| (frame, row));
        self.nose.is_some()
    }

    /// The same motor with its field turned about: it turns the other way at the same current, as if its gear did.
    pub const fn reverse(&mut self) {
        self.ratio = -self.ratio;
    }

    /// What the wheelset gets of its motor's torque through the gear, `with` it where that is positive, turning at `rate`:
    /// what the gear passes on where the motor drives it, and as much more than all of it where it drives the motor, for
    /// the teeth rub either way. About a stand they do neither yet.
    fn geared(&self, with: f64, rate: f64) -> f64 {
        let most = if with >= 0.0 { self.passes } else { 1.0 / self.passes.max(LEAST) };
        1.0 + (most - 1.0) * (rate.abs() / MESHES).min(1.0)
    }

    /// The hinge's angle and rate.
    fn turning(world: &World, set: &Wheelset) -> Option<(f64, f64)> {
        match world.joint_motion(set.axle.hinge)? {
            JointMotion::Turning { angle, rate } => Some((angle.value(), rate.value())),
            JointMotion::Sliding { .. } => None,
        }
    }

    /// Gives the motor the hinge's `angle` and `rate`.
    fn tell(&self, circuits: &mut Circuits<f64>, angle: f64, rate: f64) {
        let motion = PortMotion::Turning {
            angle: Radians::new(angle * self.ratio),
            rate: RadiansPerSecond::new(rate * self.ratio),
        };
        circuits.set_motion(self.motor, motion);
    }

    /// Before the circuits' solve: gives the motor its wheelset's turning.
    pub fn sense(&mut self, world: &World, circuits: &mut Circuits<f64>, set: &Wheelset) {
        if let Some((angle, rate)) = Self::turning(world, set) {
            self.at = angle;
            self.tell(circuits, angle, rate);
        }
    }

    /// After the solve and before the world's step: puts the motor's torque on its wheelset. False where the circuits have
    /// no such motor or the world no such hinge.
    pub fn drive(&self, world: &mut World, circuits: &Circuits<f64>, set: &Wheelset) -> bool {
        let Some(PortDrive::Torque { torque, damping }) = circuits.drive(self.motor) else { return false };
        let rate = Self::turning(world, set).map_or(0.0, |(_, rate)| rate);
        let (torque, falls) = (torque.value() * self.ratio, damping.value() * self.ratio * self.ratio);
        let gear = self.geared((torque - falls * rate) * rate.signum(), rate);
        let (torque, falls) = (torque * gear, falls * gear);
        let Some((frame, row)) = self.nose else {
            world.set_joint_drive(
                set.axle.hinge,
                Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(falls) },
            );
            return true;
        };
        // `torque − falls ω` as a cap that falls with the rate where the wheelset turns its way, and grows where it is turned back.
        let now = torque - falls * rate;
        let slope = if now * rate < 0.0 { falls } else { -falls };
        let kind = ExternalKind::Bounded { cap: torque * now.signum(), slope, rate: PAST * now.signum() };
        set.axle.turned_from(world, frame).is_some_and(|sides| world.set_external_row_sides(row, &sides))
            && world.set_external_row(row, kind)
    }

    /// After the world's step and before the circuits' commit: gives the motor how its wheelset turned over it.
    pub fn settle(&self, world: &World, circuits: &mut Circuits<f64>, set: &Wheelset) {
        if let Some((angle, _)) = Self::turning(world, set) {
            self.tell(circuits, angle, (angle - self.at) / world.settings().step.value());
        }
    }
}

/// How much faster than the train an axle's rim should run at its most pull, m/s and a share of its speed:
/// about the 2 to 5 % creep where dry and wet rails give the most (`rail.md` §8, RL-02).
const FREE: f64 = 0.3;
const CREEP: f64 = 0.05;
/// How fast an axle's share follows its slip: it falls by so much a second for each m/s its rim is past that, and by so
/// much for each m/s its slip grows. A motor that spins its light wheelset up at some 15 m/s² settles in half a second.
const FOLLOWS: f64 = 1.0;
const DAMPS: f64 = 0.35;
/// With no radar: how fast a rim may gather speed, m/s², over what any train does on its own, and what its share falls by
/// for each m/s more it gains.
const GATHERS: f64 = 1.5;
const CUTS: f64 = 1.0;

/// A locomotive's creep control: each motored axle's share of what its driver asks for.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlipControl {
    shares: Vec<f64>,
    /// Each axle's rim speed and how much faster than the train it ran, as last watched, m/s.
    was: Vec<[f64; 2]>,
}

impl SlipControl {
    /// The control of `axles` motored axles, each with its whole share.
    #[must_use]
    pub fn new(axles: usize) -> Self {
        Self { shares: vec![1.0; axles], was: vec![[0.0; 2]; axles] }
    }

    /// After a step of `time`: watches the axles' rim speeds, m/s, against its radar's `ground` speed, or the slowest axle
    /// with none, and sets their shares for the next. An axle past the count it was made for is left alone.
    pub fn watch(&mut self, rims: impl Iterator<Item = f64> + Clone, ground: Option<MetersPerSecond>, time: Seconds) {
        let h = time.value();
        if h <= 0.0 {
            return;
        }
        let slowest = || rims.clone().map(f64::abs).fold(f64::INFINITY, f64::min);
        let rolls = ground.map_or_else(slowest, |g| g.value().abs());
        for ((rim, was), share) in rims.map(f64::abs).zip(&mut self.was).zip(&mut self.shares) {
            let slip = rim - rolls;
            let [rim_was, slip_was] = core::mem::replace(was, [rim, slip]);
            let runs = if ground.is_none() { (rim - rim_was - GATHERS * h).max(0.0) } else { 0.0 };
            let step = FOLLOWS * (FREE + CREEP * rolls - slip) * h - DAMPS * (slip - slip_was) - CUTS * runs;
            *share = (*share + step).clamp(0.0, 1.0);
        }
    }

    /// Each axle's share of what the driver asks for, 0 to 1.
    #[must_use]
    pub fn shares(&self) -> &[f64] {
        &self.shares
    }
}

#[cfg(test)]
mod tests {
    use kn_net_core::{Domain, Network, Node};
    use kn_net_dc::Resistor;
    use kn_units::Ohms;

    use super::*;

    /// A gear that passes on 0.9 of its work does so whichever end drives it: a braked wheelset gives up a ninth more than
    /// its motor gets, and none is made.
    #[test]
    fn a_gear_loses_work_both_ways() {
        let mut net = Network::<f64>::default();
        let node = net.node(Domain::Electric);
        let gear = Motored::new(net.add(Resistor::new(node, Node::REFERENCE, Ohms::new(1.0))), 4.0, 0.9);
        assert!((gear.geared(1.0, 10.0) - 0.9).abs() < 1e-12 && (gear.geared(1.0, -10.0) - 0.9).abs() < 1e-12);
        assert!((gear.geared(-1.0, 10.0) - 1.0 / 0.9).abs() < 1e-12);
        assert!((gear.geared(-1.0, 0.0) - 1.0).abs() < 1e-12);
    }
}
