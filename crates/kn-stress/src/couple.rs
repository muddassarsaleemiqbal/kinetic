//! Networks coupled to the world through their mechanical ports (`kn-couple`): each step every port senses its
//! joint, the network solves, every port's drive line goes to its joint, the world steps, every port settles and
//! the network commits (`docs/decisions.md`, entry 4).

use kn_couple::{Line, Port};
use kn_net::{Element, Handle, Network, Report, Scalar};
use kn_physics::{JointId, World};
use kn_units::Seconds;

/// One port's link between an element and its joint.
trait Link<S: Scalar>: Send + Sync {
    fn sense(&mut self, world: &World, net: &mut Network<S>);
    fn drive(&self, net: &Network<S>, lines: &mut Vec<Line>);
    fn settle(&self, world: &World, net: &mut Network<S>, dt: f64);
}

/// A port on a typed element.
struct Linked<T> {
    port: Port,
    handle: Handle<T>,
}

impl<S: Scalar, T: Element<S>> Link<S> for Linked<T> {
    fn sense(&mut self, world: &World, net: &mut Network<S>) {
        self.port.sense(world, net, self.handle);
    }

    fn drive(&self, net: &Network<S>, lines: &mut Vec<Line>) {
        self.port.drive(net, self.handle, lines);
    }

    fn settle(&self, world: &World, net: &mut Network<S>, dt: f64) {
        self.port.settle(world, net, self.handle, dt);
    }
}

/// A network and its ports.
pub struct Coupled<S: Scalar> {
    /// The network.
    pub net: Network<S>,
    links: Vec<Box<dyn Link<S>>>,
    /// Solves that failed (a singular matrix).
    pub failures: u32,
    /// Solves that did not converge.
    pub unconverged: u32,
    /// The last solve's report.
    pub last: Report,
}

impl<S: Scalar> Coupled<S> {
    /// A network with no ports yet.
    #[must_use]
    pub fn new(net: Network<S>) -> Self {
        Self { net, links: Vec::new(), failures: 0, unconverged: 0, last: Report::default() }
    }

    /// Links an element's port to a joint.
    pub fn link<T: Element<S>>(&mut self, joint: JointId, handle: Handle<T>) {
        self.links.push(Box::new(Linked { port: Port::new(joint), handle }));
    }

    /// Ports.
    #[must_use]
    pub fn ports(&self) -> usize {
        self.links.len()
    }

    /// Before the solve: every port senses its joint.
    pub fn sense(&mut self, world: &World) {
        for l in &mut self.links {
            l.sense(world, &mut self.net);
        }
    }

    /// The solve; `false` if it failed.
    pub fn solve(&mut self, dt: f64) -> bool {
        match self.net.solve(Seconds::new(dt)) {
            Ok(r) => {
                self.last = r;
                if !r.converged {
                    self.unconverged += 1;
                }
                true
            }
            Err(_) => {
                self.failures += 1;
                false
            }
        }
    }

    /// After a solve: every port's drive line.
    pub fn drive(&self, lines: &mut Vec<Line>) {
        for l in &self.links {
            l.drive(&self.net, lines);
        }
    }

    /// After the world's step: every port settles.
    pub fn settle(&mut self, world: &World, dt: f64) {
        for l in &self.links {
            l.settle(world, &mut self.net, dt);
        }
    }

    /// The commit.
    pub fn commit(&mut self) {
        self.net.commit();
    }
}

#[cfg(test)]
mod tests;
