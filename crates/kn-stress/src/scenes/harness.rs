//! Scene C: a DC harness of about 10,000 nodes and 20,000 elements at scale 1, switching every step.
//!
//! The harness is zones of 50 circuits, each zone a 12 V lead-acid battery feeding a bus through a 300 A main fuse
//! and a 35 mm² cable. Each circuit is a blade fuse, a switch and a PVC cable with its own heat node, then one of
//! four loads: a lamp; a lamp behind a rectifier diode; a relay whose coil the switch feeds and whose contact feeds
//! a lamp from the bus through its own fuse; or a stalled DC motor that draws several times its fuse's rating
//! until the fuse blows (ISO 8820-3 blade fuses, ISO 7588-1 relays). Every step one switch in a hundred toggles,
//! so the topology changes every step, and the stalled motors' fuses blow within the first seconds.

use kn_net::dc::{Battery, DcMotor, Diode, Fuse, Lamp, Relay, Switch};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Amps, Coulombs, Henries, Ohms, VoltSecondsPerRadian, Volts, Watts};

use crate::composite::{Composite, Part};
use crate::rng::Rng;
use crate::scenes::machine::coupled_world;
use crate::scenes::parts::cable;
use crate::{Coupled, Stage};

/// Circuits a zone.
const PER_ZONE: usize = 50;
/// Zones at scale 1 (about 10,000 nodes).
const ZONES: usize = 44;
/// One switch in this many is toggled every step.
const TOGGLED: usize = 100;

/// The harness as a part of a scene: its switches, toggled from its own seeded stream.
pub struct Harness {
    pub(crate) net: usize,
    switches: Vec<Handle<Switch>>,
    batteries: Vec<Handle<Battery>>,
    pub(crate) fuses: Vec<Handle<Fuse>>,
    rng: Rng,
}

/// One circuit off the bus: fuse, switch, cable and its load.
pub(crate) fn circuit(net: &mut Network<f64>, rng: &mut Rng, bus: Node) -> (Handle<Switch>, Vec<Handle<Fuse>>) {
    let (f, s, m) = (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
    let rating = [5.0, 7.5, 10.0, 15.0].get(rng.below(4)).copied().unwrap_or(10.0);
    let mut fuses = vec![net.add(Fuse::blade(bus, f, Amps::new(rating)))];
    let switch = net.add(Switch::new(f, s));
    cable(net, s, m, rng.range(1.0, 8.0), 1.0);
    let watts = Watts::new(rng.range(5.0, 55.0));
    match rng.below(4) {
        0 => {
            net.add(Lamp::new(m, Node::REFERENCE, Volts::new(12.0), watts));
        }
        1 => {
            let d = net.node(Domain::Electric);
            net.add(Diode::rectifier(m, d));
            net.add(Lamp::new(d, Node::REFERENCE, Volts::new(12.0), watts));
        }
        2 => {
            let (feed, lamp) = (net.node(Domain::Electric), net.node(Domain::Electric));
            net.add(Relay::automotive([m, Node::REFERENCE, feed, lamp]));
            fuses.push(net.add(Fuse::blade(bus, feed, Amps::new(15.0))));
            net.add(Lamp::new(lamp, Node::REFERENCE, Volts::new(12.0), watts));
        }
        _ => {
            // A small motor held still: 12 V over 0.4 Ω, about 30 A against a fuse of at most 15 A.
            let k = VoltSecondsPerRadian::new(0.02);
            net.add(DcMotor::new(m, Node::REFERENCE, k, Ohms::new(0.4), Henries::new(5e-4)));
        }
    }
    (switch, fuses)
}

impl Harness {
    /// Builds a harness of scale `k` into `stage`.
    pub fn add(stage: &mut Stage, k: u32, seed: u64) -> Self {
        Self::add_with(stage, k, seed, kn_net::Settings::default())
    }

    /// Builds a harness of scale `k` into `stage`, its network solved with `settings`.
    pub(crate) fn add_with(stage: &mut Stage, k: u32, seed: u64, settings: kn_net::Settings) -> Self {
        Self::zoned(stage, ZONES * usize::try_from(k.max(1)).unwrap_or(1), seed, settings)
    }

    /// Has its network solved once a frame, as a scene's is that nothing else reads, or at every tick.
    pub(crate) fn once_a_frame(&self, stage: &mut Stage, once: bool) {
        if let Some(c) = stage.nets.get_mut(self.net) {
            c.once_a_frame(once);
        }
    }

    /// A harness of `zones` zones, its network solved with `settings`.
    pub(crate) fn zoned(stage: &mut Stage, zones: usize, seed: u64, settings: kn_net::Settings) -> Self {
        let mut rng = Rng::new(seed ^ 0xC0FF_EE00);
        let mut c = Coupled::new(Network::<f64>::new(settings));
        let (mut switches, mut fuses, mut batteries) = (Vec::new(), Vec::new(), Vec::new());
        for _ in 0..zones {
            let net = &mut c.net;
            let (pos, fed, bus) = (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
            let capacity = Coulombs::from_amp_hours(200.0);
            batteries.push(net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.004), capacity)));
            fuses.push(net.add(Fuse::blade(pos, fed, Amps::new(300.0))));
            cable(net, fed, bus, 2.0, 35.0);
            for _ in 0..PER_ZONE {
                let (s, f) = circuit(net, &mut rng, bus);
                switches.push(s);
                fuses.extend(f);
            }
        }
        // Half the switches start closed.
        for &s in &switches {
            if rng.chance(0.5)
                && let Some(sw) = c.net.get_mut(s)
            {
                sw.closed = true;
            }
        }
        stage.nets.push(c);
        Self { net: stage.nets.len() - 1, switches, batteries, fuses, rng }
    }

    /// The batteries' charge together, C.
    pub(crate) fn charge(&self, net: &Network<f64>) -> f64 {
        self.batteries.iter().filter_map(|&b| net.get(b)).map(|b| b.charge().value()).sum()
    }

    /// Where its switching stands.
    pub(crate) const fn at(&self) -> &Rng {
        &self.rng
    }

    /// Where its switching stands, to put back.
    pub(crate) fn switching(&mut self) -> &mut Rng {
        &mut self.rng
    }

    /// Fuses blown so far.
    pub(crate) fn blown(&self, stage: &Stage) -> usize {
        let Some(c) = stage.nets.get(self.net) else { return 0 };
        self.fuses.iter().filter(|&&f| c.net.get(f).is_some_and(Fuse::blown)).count()
    }
}

impl Part for Harness {
    fn control(&mut self, stage: &mut Stage, _: f64, _: u64) -> bool {
        let Some(c) = stage.nets.get_mut(self.net) else { return false };
        let n = self.switches.len();
        let mut changed = false;
        for _ in 0..(n / TOGGLED).max(1) {
            let pick = self.rng.below(n.max(1));
            if let Some(sw) = self.switches.get(pick).and_then(|&s| c.net.get_mut(s)) {
                sw.closed = !sw.closed;
                changed = true;
            }
        }
        changed
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        (0, 0, 0, 0)
    }

    fn status(&self, stage: &Stage) -> String {
        format!("{} of {} fuses blown", self.blown(stage), self.fuses.len())
    }
}

impl crate::archipelago::Movable for Harness {
    fn renumber(&mut self, nets: usize, _: usize, _: &kn_physics::Absorbed) {
        self.net += nets;
    }
}

/// Scene C at scale `k`.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let harness = Harness::add(&mut stage, k, seed);
    Composite::new(stage, vec![Box::new(harness)], 4)
}
