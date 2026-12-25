//! A cylinder in a hydraulic circuit with what hangs on its rod, moving along one line: the work it does on a bench.

use kn_net::fluid::Cylinder;
use kn_net::{Handle, Network, PortDrive, PortMotion, PortRates};
use kn_units::{Meters, MetersPerSecond};

/// A ram: its cylinder, the mass it moves as its rod feels it, and where its rod stands.
#[derive(Clone, Copy, Debug)]
pub(super) struct Ram {
    pub(super) cylinder: Handle<Cylinder>,
    /// kg at the rod.
    pub(super) mass: f64,
    pub(super) stroke: f64,
    /// The rod's travel, m, and speed, m/s.
    pub(super) at: f64,
    pub(super) speed: f64,
}

/// The end stops' stiffness, N/m, and damping, N·s/m (this bench's choice).
const STOP: (f64, f64) = (2e8, 2e6);

impl Ram {
    fn motion(&self) -> PortMotion {
        PortMotion::Sliding { travel: Meters::new(self.at), rate: MetersPerSecond::new(self.speed) }
    }

    /// Tells the circuit how its rod moves, ahead of the circuit's solve, and that it moves by its new speed.
    pub(super) fn sense(&self, net: &mut Network<f64>) {
        net.set_rates(self.cylinder, PortRates::Between(1));
        net.set_motion(self.cylinder, self.motion());
    }

    /// Moves its rod by the solved circuit's push and what else works on it: `force`, N, along its way out, and `drag`, N·s/m, against
    /// how it moves. The circuit is told, ready for its commit.
    pub(super) fn step(&mut self, net: &mut Network<f64>, (force, drag): (f64, f64), dt: f64) {
        let (push, eases) = match net.drive(self.cylinder) {
            Some(PortDrive::Force { force, damping }) => (force.value(), damping.value()),
            _ => (0.0, 0.0),
        };
        let past = if self.at < 0.0 { self.at } else { (self.at - self.stroke).max(0.0) };
        let (stiff, holds) = if past == 0.0 { (0.0, 0.0) } else { STOP };
        let all = push + force - stiff * past;
        self.speed = (self.mass * self.speed + dt * all) / (self.mass + dt * (eases + drag + holds + dt * stiff));
        self.at += self.speed * dt;
        self.sense(net);
    }
}
