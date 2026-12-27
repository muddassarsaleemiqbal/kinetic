//! Networks coupled to the world through their mechanical ports (`kn-couple`): each step every port senses its
//! joint, the network solves, every port's drive line goes to its joint, the world steps, every port settles and
//! the network commits (`docs/decisions.md`, entry 4).

use kn_couple::{Groups, Joints, Line, Port, Search};
use kn_lod_mech::FRAME;
use kn_net::{Element, Handle, Network, PortDrive, Report, Scalar};
use kn_physics::{Absorbed, JointId, JointMotion, World};
use kn_units::Seconds;

/// One port's link between an element and its joint.
trait Link<S: Scalar>: Send + Sync {
    /// The joint it drives.
    fn joint(&self) -> JointId;
    /// Its element's index in its network.
    fn element(&self) -> usize;
    fn sense(&mut self, world: &dyn Joints, net: &mut Network<S>);
    /// Senses as [`Link::sense`] does, but at `rate` (a step taken again, `Coupled::retry`).
    fn sense_at(&mut self, world: &dyn Joints, net: &mut Network<S>, rate: f64);
    fn drive(&self, net: &Network<S>, lines: &mut Vec<Line>);
    fn settle(&mut self, world: &dyn Joints, net: &mut Network<S>, dt: f64);
    /// The rate it last sensed at, and the mean rate it last settled at.
    fn rates(&self) -> (f64, Option<f64>);
    /// Its line's fall with its rate, from the network's last solve.
    fn fall(&self, net: &Network<S>) -> f64;
    /// Its joint renumbered, its world taken into another (`World::absorb`).
    fn renumber(&mut self, ids: &Absorbed);
}

/// A port on a typed element, the rate it last sensed at, and its joint's mean rate over the step as last settled.
struct Linked<T> {
    port: Port,
    handle: Handle<T>,
    rate: f64,
    mean: Option<f64>,
}

impl<S: Scalar, T: Element<S>> Link<S> for Linked<T> {
    fn joint(&self) -> JointId {
        self.port.joint
    }

    fn element(&self) -> usize {
        self.handle.index()
    }

    fn sense(&mut self, world: &dyn Joints, net: &mut Network<S>) {
        self.rate = match world.motion(self.port.joint) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            Some(JointMotion::Sliding { rate, .. }) => rate.value(),
            None => 0.0,
        };
        self.port.sense(world, net, self.handle);
    }

    fn sense_at(&mut self, world: &dyn Joints, net: &mut Network<S>, rate: f64) {
        self.rate = rate;
        self.port.sense_at(world, net, self.handle, rate);
    }

    fn drive(&self, net: &Network<S>, lines: &mut Vec<Line>) {
        self.port.drive(net, self.handle, lines);
    }

    fn settle(&mut self, world: &dyn Joints, net: &mut Network<S>, dt: f64) {
        self.mean = self.port.mean_rate(world, dt);
        self.port.settle(world, net, self.handle, dt);
    }

    fn rates(&self) -> (f64, Option<f64>) {
        (self.rate, self.mean)
    }

    fn fall(&self, net: &Network<S>) -> f64 {
        match net.drive(self.handle) {
            Some(PortDrive::Torque { damping, .. }) => damping.value(),
            Some(PortDrive::Force { damping, .. }) => damping.value(),
            None => 0.0,
        }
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
    /// What a step taken again goes back to, kept at the step's start while its groups are coupled ([`Coupled::keep`]).
    kept: Option<Kept>,
    /// The rates each try of the step is linearised at (`kn_couple::Search`), from its first solve's lines.
    search: Option<Search>,
    /// Its solve's report, kept when its commit was finished ahead of it ([`Coupled::finish`]).
    solved: Option<Report>,
    /// When it is solved, if once a frame ([`Coupled::once_a_frame`]).
    turns: Option<Turns>,
}

/// The turns of a network solved once a frame: at the frame's first tick over the whole of it.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Turns {
    /// The ticks still to come that its last solve reached over.
    ahead: u32,
    /// Whether this tick's was its turn.
    now: bool,
}

/// A network's step's start, as [`Coupled::keep`] keeps it: its groups' couplings and its counts (the network itself
/// goes back by `Network::rewind`).
struct Kept {
    groups: Groups,
    counts: [u32; 4],
    last: Report,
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
            kept: None,
            search: None,
            solved: None,
            turns: None,
        }
    }

    /// Has the step driver solve it at every fourth tick over four ticks at once, or at every tick (decision §1671).
    /// For one that moves nothing and that nothing moves: lamps, relays, fuses and what feeds them. With a port it is
    /// solved at every tick all the same.
    pub fn once_a_frame(&mut self, once: bool) {
        self.turns = once.then(Turns::default);
    }

    /// Links an element's port to a joint.
    pub fn link<T: Element<S>>(&mut self, joint: JointId, handle: Handle<T>) {
        self.links.push(Box::new(Linked { port: Port::new(joint), handle, rate: 0.0, mean: None }));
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
            // A port on a joint locked where it stands (`World::lock_joints`) keeps its whole line, which is what holds
            // the joint: it has no motion for the world to solve.
            let ports: Vec<(usize, JointId)> =
                self.links.iter().map(|l| (l.element(), l.joint())).filter(|&(_, j)| !world.is_locked(j)).collect();
            self.groups.couple(world, self.net.port_groups(), &ports, lines);
            if self.kept.is_some() && self.search.is_none() {
                self.search = Some(Search::new(self.links.iter().map(|l| l.fall(&self.net)).collect()));
            }
        }
    }

    /// Which compliant couplings its groups made, and which the world refused, as bytes (decisions §124): a network's
    /// own save does not hold them, as they are the coupling's, not the network's.
    ///
    /// # Errors
    ///
    /// If they cannot be written ([`kn_save::Error`]).
    pub fn save_groups(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(&(&self.groups, self.turns))
    }

    /// Reads [`Coupled::save_groups`]'s bytes back. Nothing changes if they cannot be read.
    ///
    /// # Errors
    ///
    /// If `bytes` is not a whole save of them ([`kn_save::Error`]).
    pub fn load_groups(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        (self.groups, self.turns) = kn_save::from_bytes(bytes)?;
        Ok(())
    }

    /// Before it senses, once a step: keeps its state if its groups are coupled in the world (a commit can then depart
    /// from the line the world's step took them on, and the step be taken again: `docs/decisions.md` §138); whether it
    /// kept. A real-valued network's alone ([`Grouped`]).
    pub fn keep(&mut self) -> bool
    where
        S: Grouped,
    {
        self.kept = None;
        self.search = None;
        if !S::GROUPED || !self.groups.coupled() {
            return false;
        }
        let counts = [self.failures, self.unconverged, self.short_stepped, self.singular];
        self.kept = Some(Kept { groups: self.groups.clone(), counts, last: self.last });
        true
    }

    /// After [`Coupled::finish`]: whether the commit departed from its groups' line by more than [`DEPARTED`]
    /// (`Network::departure`).
    #[must_use]
    pub fn departed(&self) -> bool {
        self.kept.is_some() && self.net.departure() > DEPARTED
    }

    /// The step taken again: the network back to its solve's start (`Network::rewind`), its couplings and counts to
    /// what [`Coupled::keep`] kept, every port sensed on `world` (the world as it was at
    /// the step's start) and solved again over `dt`, s. If `at_end` (its commit departed) each port's rate is the
    /// next its search gives from the try undone (`kn_couple::Search`: Newton's method, the rates that try ended at,
    /// safeguarded where tries turn back); else the rate the try undone was linearised at. Nothing if it kept
    /// nothing.
    pub fn retry(&mut self, world: &dyn Joints, at_end: bool, dt: f64)
    where
        S: Grouped,
    {
        let Some(kept) = self.kept.as_ref() else { return };
        self.net.rewind();
        self.solved = None;
        self.groups.clone_from(&kept.groups);
        [self.failures, self.unconverged, self.short_stepped, self.singular] = kept.counts;
        self.last = kept.last;
        let tried: Vec<(f64, Option<f64>)> = self.links.iter().map(|l| l.rates()).collect();
        let ended: Option<Vec<f64>> = tried.iter().map(|t| t.1).collect();
        let at: Vec<f64> = tried.iter().map(|t| t.0).collect();
        let rates = match (at_end, ended, self.search.as_mut()) {
            (true, Some(ended), Some(search)) => search.next(&at, &ended),
            _ => at,
        };
        for (l, rate) in self.links.iter_mut().zip(rates) {
            l.sense_at(world, &mut self.net, rate);
        }
        let _ = self.solve(dt);
    }

    /// After the world's step: every port settles.
    pub fn settle(&mut self, world: &dyn Joints, dt: f64) {
        for l in &mut self.links {
            l.settle(world, &mut self.net, dt);
        }
    }

    /// After it settles, for a network that kept ([`Coupled::keep`]): its commit's finish (`Network::finish`), which
    /// [`Coupled::departed`] reads; [`Coupled::commit`] then advances it.
    pub fn finish(&mut self) {
        self.solved = Some(self.net.report());
        self.net.finish();
    }

    /// The commit, its outcome counted as the solve's is: its Newton finish can fold, or fail to converge, where the
    /// solve did not.
    pub fn commit(&mut self) {
        let before = self.solved.take().unwrap_or_else(|| self.net.report());
        self.net.commit();
        let after = self.net.report();
        if before.converged && !after.converged {
            self.unconverged += 1;
        }
        self.short_stepped += u32::from(after.substeps > before.substeps);
    }
}

/// The departure from its groups' line (`Network::departure`, a multiple of the move the step's linearisation made)
/// past which a commit takes the step again.
pub const DEPARTED: f64 = 0.5;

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
        let mut over = 1;
        if self.links.is_empty()
            && let Some(turns) = &mut self.turns
        {
            turns.now = turns.ahead == 0;
            if !turns.now {
                turns.ahead -= 1;
                return;
            }
            (over, turns.ahead) = (FRAME, FRAME - 1);
        }
        // A failed solve is counted on the network (`failures`); the step goes on, as it always has.
        let _ = Self::solve(self, dt * f64::from(over));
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

    fn keep(&mut self, _world: &World) -> bool {
        Self::keep(self)
    }

    fn finish(&mut self) {
        Self::finish(self);
    }

    fn departed(&self) -> bool {
        Self::departed(self)
    }

    fn retry(&mut self, world: &World, at_end: bool, dt: f64) {
        Self::retry(self, world, at_end, dt);
    }

    fn settle(&mut self, world: &World, dt: f64) {
        Self::settle(self, world, dt);
    }

    fn commit(&mut self) {
        if !self.links.is_empty() || self.turns.is_none_or(|t| t.now) {
            Self::commit(self);
        }
    }
}
