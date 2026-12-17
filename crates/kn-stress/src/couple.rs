//! Networks coupled to the world through their mechanical ports (`kn-couple`): each step every port senses its
//! joint, the network solves, every port's drive line goes to its joint, the world steps, every port settles and
//! the network commits (`docs/decisions.md`, entry 4).

use kn_couple::{Groups, Joints, Line, Port};
use kn_net::{Element, Handle, Network, Report, Scalar};
use kn_physics::{Absorbed, JointId, World};
use kn_units::Seconds;

/// One port's link between an element and its joint.
trait Link<S: Scalar>: Send + Sync {
    /// The joint it drives.
    fn joint(&self) -> JointId;
    /// Its element's index in its network.
    fn element(&self) -> usize;
    fn sense(&mut self, world: &dyn Joints, net: &mut Network<S>);
    fn drive(&self, net: &Network<S>, lines: &mut Vec<Line>);
    fn settle(&self, world: &dyn Joints, net: &mut Network<S>, dt: f64);
    /// Its joint renumbered, its world taken into another (`World::absorb`).
    fn renumber(&mut self, ids: &Absorbed);
}

/// A port on a typed element.
struct Linked<T> {
    port: Port,
    handle: Handle<T>,
}

impl<S: Scalar, T: Element<S>> Link<S> for Linked<T> {
    fn joint(&self) -> JointId {
        self.port.joint
    }

    fn element(&self) -> usize {
        self.handle.index()
    }

    fn sense(&mut self, world: &dyn Joints, net: &mut Network<S>) {
        self.port.sense(world, net, self.handle);
    }

    fn drive(&self, net: &Network<S>, lines: &mut Vec<Line>) {
        self.port.drive(net, self.handle, lines);
    }

    fn settle(&self, world: &dyn Joints, net: &mut Network<S>, dt: f64) {
        self.port.settle(world, net, self.handle, dt);
    }

    fn renumber(&mut self, ids: &Absorbed) {
        self.port.joint = ids.joint(self.port.joint);
    }
}

/// A network and its ports.
pub struct Coupled<S: Scalar> {
    /// The network.
    pub net: Network<S>,
    links: Vec<Box<dyn Link<S>>>,
    /// Solves that failed (a singular matrix).
    pub failures: u32,
    /// Solves or commits that did not converge.
    pub unconverged: u32,
    /// Solves or commits that converged only in short steps (`kn-net-core`, `network::substep`): counted apart, so a
    /// gate's "no unconverged solve" says how many steps folded.
    pub short_stepped: u32,
    /// Parts whose matrix could not be factorised, over every solve.
    pub singular: u32,
    /// The last solve's report.
    pub last: Report,
    /// Its ports coupled through its nodes, as the world's compliant couplings (`kn-couple`, `group.rs`).
    groups: Groups,
}

impl<S: Scalar> Coupled<S> {
    /// A network with no ports yet.
    #[must_use]
    pub fn new(net: Network<S>) -> Self {
        Self {
            net,
            links: Vec::new(),
            failures: 0,
            unconverged: 0,
            short_stepped: 0,
            singular: 0,
            last: Report::default(),
            groups: Groups::new(),
        }
    }

    /// Links an element's port to a joint.
    pub fn link<T: Element<S>>(&mut self, joint: JointId, handle: Handle<T>) {
        self.links.push(Box::new(Linked { port: Port::new(joint), handle }));
    }

    /// Every port's joint renumbered, its world taken into another (`World::absorb`).
    pub fn renumber(&mut self, ids: &Absorbed) {
        for l in &mut self.links {
            l.renumber(ids);
        }
        self.groups.renumber(ids);
    }

    /// Ports.
    #[must_use]
    pub fn ports(&self) -> usize {
        self.links.len()
    }

    /// Whether every port's drive can be set without waking anything (`World::drive_awake`).
    pub(crate) fn drives_awake(&self, world: &World) -> bool {
        self.links.iter().all(|l| world.drive_awake(l.joint()))
    }

    /// Before the solve: every port senses its joint.
    pub fn sense(&mut self, world: &dyn Joints) {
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
                self.short_stepped += u32::from(r.substeps > 0);
                self.singular += r.singular;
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

    /// Before the step: has the network find its port groups from now on (`Network::find_port_groups`) and adds the
    /// couplings they need (`kn_couple::Groups::prepare`). A real-valued network's alone ([`Grouped`]).
    pub fn prepare(&mut self, world: &mut World)
    where
        S: Grouped,
    {
        if S::GROUPED {
            self.net.find_port_groups(true);
            self.groups.prepare(world);
        }
    }

    /// After a solve and its drive lines (`lines`, its own): its port groups on their couplings, the lines on their
    /// joints given up what the couplings carry (`kn_couple::Groups::couple`).
    pub fn couple(&mut self, world: &mut World, lines: &mut [Line])
    where
        S: Grouped,
    {
        if S::GROUPED {
            let ports: Vec<(usize, JointId)> = self.links.iter().map(|l| (l.element(), l.joint())).collect();
            self.groups.couple(world, self.net.port_groups(), &ports, lines);
        }
    }

    /// Which compliant couplings its groups made, and which the world refused, as bytes (decisions §124): a network's
    /// own save does not hold them, as they are the coupling's, not the network's.
    ///
    /// # Errors
    ///
    /// If they cannot be written ([`kn_save::Error`]).
    pub fn save_groups(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(&self.groups)
    }

    /// Reads [`Coupled::save_groups`]'s bytes back. Nothing changes if they cannot be read.
    ///
    /// # Errors
    ///
    /// If `bytes` is not a whole save of them ([`kn_save::Error`]).
    pub fn load_groups(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        self.groups = kn_save::from_bytes(bytes)?;
        Ok(())
    }

    /// After the world's step: every port settles.
    pub fn settle(&mut self, world: &dyn Joints, dt: f64) {
        for l in &self.links {
            l.settle(world, &mut self.net, dt);
        }
    }

    /// The commit, its outcome counted as the solve's is: its Newton finish can fold, or fail to converge, where the
    /// solve did not.
    pub fn commit(&mut self) {
        let before = self.net.report();
        self.net.commit();
        let after = self.net.report();
        if before.converged && !after.converged {
            self.unconverged += 1;
        }
        self.short_stepped += u32::from(after.substeps > before.substeps);
    }
}

#[cfg(test)]
mod tests;

/// Whether a network's scalar lets it couple its port groups in the multibody step: a real one's potentials are
/// pressures and voltages, an AC network's are phasors, which a joint's rows cannot carry (`kn-net-core`,
/// `network/group.rs`); finding them there would cost its every solve for nothing.
pub trait Grouped: Scalar {
    /// Whether it couples its port groups.
    const GROUPED: bool;
}

impl Grouped for f64 {
    const GROUPED: bool = true;
}

impl Grouped for kn_math::Complex {
    const GROUPED: bool = false;
}

impl<S: Grouped> kn_couple_lod::Domain for Coupled<S>
where
    Self: Send,
{
    fn ports(&self) -> usize {
        Self::ports(self)
    }

    fn drives_awake(&self, world: &World) -> bool {
        Self::drives_awake(self, world)
    }

    fn sense(&mut self, world: &World) {
        Self::sense(self, world);
    }

    fn solve(&mut self, dt: f64) {
        // A failed solve is counted on the network (`failures`); the step goes on, as it always has.
        let _ = Self::solve(self, dt);
    }

    fn prepare(&mut self, world: &mut World) {
        Self::prepare(self, world);
    }

    fn drive(&self, lines: &mut Vec<Line>) {
        Self::drive(self, lines);
    }

    fn couple(&mut self, world: &mut World, lines: &mut [Line]) {
        Self::couple(self, world, lines);
    }

    fn settle(&mut self, world: &World, dt: f64) {
        Self::settle(self, world, dt);
    }

    fn commit(&mut self) {
        Self::commit(self);
    }
}
