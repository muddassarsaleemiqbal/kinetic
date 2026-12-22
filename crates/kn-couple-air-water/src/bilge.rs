//! A bilge pump on its boat's own battery (`air-water-hydro.md` §6.2; plan 1.23): a float switch, a fuse and a motor in
//! an electric network, the pump on the motor's shaft, and the hose from the room's sump to a fitting through the hull.
//!
//! - **The pump** follows the affinity laws from its design point (Karassik et al., *Pump Handbook*, 4th ed., 2008): a head of
//!   `H₀ ω̂²` at no flow, `H₀` the design's 1.5 times over, falling with `Q²` through the design point. The hose loses head as `Q²` too, so
//!   the flow is where what is left of the head lifts the water from the sump's level to the outlet, or to the sea over a
//!   drowned outlet.
//! - **The motor** (`kn_net_dc::DcMotor`) speeds the impeller until its torque, falling as the battery sags and its own
//!   voltage rises, meets the water's. The battery runs down by what the motor draws: a leak the pump can hold sinks the
//!   boat hours later, when it goes flat.
//! - **The float** closes the switch when the water in the room stands over it and opens it once the sump is all but dry.
//! - **A siphon:** a pump that stops below a drowned outlet with no check valve lets the sea in through its own hose.
//!
//! The caller steps the network, which other loads may share, between [`BilgePump::ask`] and [`BilgePump::pump`].

use kn_flood::Flooding;
use kn_math::{DQuat, DVec3, det};
use kn_net_core::{Handle, Network, Node, PortMotion};
use kn_net_dc::{DcMotor, Fuse, Switch};
use kn_units::{
    Amps, CubicMeters, CubicMetersPerSecond, Henries, KilogramMetersSquared, KilogramsPerCubicMeter, Meters,
    MetersPerSecondSquared, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian,
};

/// The head at no flow over the design's, a small centrifugal pump's.
const SHUT_OFF: f64 = 1.5;

/// A pump, its motor and its hose.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rating {
    /// The design point: the shaft's speed, the flow, the head and the pump's efficiency there.
    pub speed: RadiansPerSecond,
    /// The flow.
    pub flow: CubicMetersPerSecond,
    /// The head.
    pub head: Meters,
    /// The efficiency.
    pub efficiency: f64,
    /// The head the hose and its fittings lose at the design's flow.
    pub hose: Meters,
    /// The motor's constant.
    pub motor: VoltSecondsPerRadian,
    /// Its armature's resistance and inductance.
    pub armature: (Ohms, Henries),
    /// The turning parts' inertia.
    pub inertia: KilogramMetersSquared,
    /// Its fuse.
    pub fuse: Amps,
}

/// Where a pump stands in a hull, the hull's body axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Place {
    /// The room it empties, by its index in the hull's list.
    pub room: usize,
    /// Its inlet, at the bottom of the room.
    pub sump: DVec3,
    /// How far over the inlet the float switches it on.
    pub float: Meters,
    /// Where its hose goes out through the hull.
    pub outlet: DVec3,
    /// Whether a check valve stops the sea coming back.
    pub check: bool,
}

/// A bilge pump in a hull and in its electric network.
#[derive(Debug)]
pub struct BilgePump {
    /// What it is.
    pub rating: Rating,
    /// Where it stands.
    pub place: Place,
    fuse: Handle<Fuse>,
    switch: Handle<Switch>,
    motor: Handle<DcMotor>,
    speed: f64,
    turned: f64,
    flow: f64,
}

impl BilgePump {
    /// A pump of `rating` at `place`, wired to `net` from the battery's `supply` through its fuse and float switch and back
    /// to the reference.
    #[must_use]
    pub fn new(net: &mut Network<f64>, supply: Node, rating: Rating, place: Place) -> Self {
        let [fused, switched] = [(); 2].map(|()| net.node(kn_net_core::Domain::Electric));
        let fuse = net.add(Fuse::blade(supply, fused, rating.fuse));
        let switch = net.add(Switch::new(fused, switched));
        let (resistance, inductance) = rating.armature;
        let motor = net.add(DcMotor::new(switched, Node::REFERENCE, rating.motor, resistance, inductance));
        Self { rating, place, fuse, switch, motor, speed: 0.0, turned: 0.0, flow: 0.0 }
    }

    /// What it moves overboard now; negative while the sea siphons in through it.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// How fast it turns.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speed)
    }

    /// Whether its fuse has blown.
    #[must_use]
    pub fn blown(&self, net: &Network<f64>) -> bool {
        net.get(self.fuse).is_some_and(Fuse::blown)
    }

    /// The water over its inlet, m, with the hull at `pose`.
    fn over(&self, flooding: &Flooding, pose: (DVec3, DQuat)) -> Option<(f64, f64)> {
        let level = flooding.compartments().get(self.place.room)?.sound(pose).level.value();
        Some((level - (pose.0 + pose.1 * self.place.sump).y, level))
    }

    /// Before the network's step: the float's switch, and the motor's speed.
    pub fn ask(&self, net: &mut Network<f64>, flooding: &Flooding, pose: (DVec3, DQuat)) {
        let over = self.over(flooding, pose).map_or(0.0, |(over, _)| over);
        if let Some(switch) = net.get_mut(self.switch) {
            // The float hangs: on over its height, off at a tenth of it.
            let falls = if switch.closed { 0.1 } else { 1.0 };
            switch.closed = over > falls * self.place.float.value();
        }
        let motion = PortMotion::Turning { angle: Radians::new(self.turned), rate: RadiansPerSecond::new(self.speed) };
        net.set_motion(self.motor, motion);
    }

    /// After it: turns the pump on the motor's torque over `dt` and moves the water, of `density` under `gravity`, from the room
    /// to a sea at `sea`. Returns what went overboard.
    pub fn pump(
        &mut self,
        net: &Network<f64>,
        flooding: &mut Flooding,
        pose: (DVec3, DQuat),
        (density, gravity, sea): (KilogramsPerCubicMeter, MetersPerSecondSquared, Meters),
        dt: Seconds,
    ) -> CubicMeters {
        let none = CubicMeters::new(0.0);
        let (Some((over, level)), Some(motor)) = (self.over(flooding, pose), net.get(self.motor)) else { return none };
        let outlet = (pose.0 + pose.1 * self.place.outlet).y;
        let drowned = sea.value() > outlet;
        let lift = det::max(outlet, sea.value()) - level;
        let weight = density.value() * gravity.value();
        // Where the water in the sump no longer covers the inlet it draws air and carries nothing.
        let primed = over > 0.0;
        let rating = self.rating;
        let load = |speed: f64| if primed { rating.water(speed, lift, weight) } else { (0.0, 0.0) };
        let (_, torque) = load(self.speed);
        let nudge = det::max(1e-3 * self.speed, 1e-3);
        let slope = det::max((load(self.speed + nudge).1 - torque) / nudge, 0.0);
        let (resistance, inductance) = self.rating.armature;
        let k = self.rating.motor.value();
        let damping = k * k / (resistance.value() + inductance.value() / dt.value());
        let change = (motor.torque().value() - torque) / (self.rating.inertia.value() / dt.value() + damping + slope);
        self.speed = det::max(self.speed + change, 0.0);
        self.turned = (self.turned + self.speed * dt.value()).rem_euclid(core::f64::consts::TAU);
        let (flow, _) = load(self.speed);
        self.flow = if flow > 0.0 || (drowned && !self.place.check && lift > 0.0) { flow } else { 0.0 };
        if self.flow >= 0.0 {
            let moved = flooding.pump(self.place.room, CubicMeters::new(self.flow * dt.value()));
            self.flow = moved.value() / dt.value();
            moved
        } else {
            flooding.pour(self.place.room, CubicMeters::new(-self.flow * dt.value()));
            CubicMeters::new(self.flow * dt.value())
        }
    }
}

impl Rating {
    /// The flow and the torque at `speed` against `lift` of water weighing `weight` a cubic metre.
    fn water(&self, speed: f64, lift: f64, weight: f64) -> (f64, f64) {
        let (design, head) = (det::max(self.flow.value(), 1e-9), self.head.value());
        let turns = speed / self.speed.value();
        let push = SHUT_OFF * head * turns * turns - lift;
        let resists = ((SHUT_OFF - 1.0) * head + self.hose.value()) / (design * design);
        let flow = push.signum() * det::sqrt(push.abs() / resists);
        let share = det::clamp(flow / (design * det::max(turns, 1e-9)), 0.0, 1.5);
        let made = det::max(head * turns * turns * (SHUT_OFF - (SHUT_OFF - 1.0) * share * share), 0.0);
        // `ρ g Q H / (η ω)` with the efficiency `η_d x (2 − x)` either side of the design's flow.
        (flow, weight * design * made / (self.speed.value() * self.efficiency * (2.0 - share)))
    }
}

#[cfg(test)]
mod tests;
