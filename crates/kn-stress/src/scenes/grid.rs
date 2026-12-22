//! Scene D: an unbalanced three-phase grid of 5,000 buses at scale 1 (each bus three phases and a neutral), with
//! transformers, loads, protection, and faults that trip breakers.
//!
//! Four 690 V, 1 MVA generators each feed a 1 MVA Dyn11 690/400 V transformer, its star point earthed, and 25 radial
//! feeders of 50 buses: each bus 30 m of 4 × 95 mm² copper cable (0.193 + j0.080 Ω/km a conductor) from the last
//! and a star load of 0.5 to 4 kW a phase, unbalanced, at a lagging power factor of 0.85 to 0.98. Each feeder starts
//! at a 250 A moulded-case breaker (magnetic C), with a 125 A one halfway, and a fault point at its third bus.
//! Every half second a fault (phase to earth, or three-phase) is applied at a feeder's fault point for three steps; the
//! breakers it trips are closed again a second later. The generators turn at their rated speed.

use kn_math::Complex;
use kn_net::ac::{Breaker, Fault, FaultKind, Generator, Line, Load, Transformer};
use kn_net::{Domain, Handle, Network, Node, PortMotion};
use kn_units::{Amps, Henries, Ohms, Radians, RadiansPerSecond, VoltAmperes, Volts, Watts};

use crate::composite::{Composite, Part};
use crate::rng::Rng;
use crate::scenes::machine::coupled_world;
use crate::{Coupled, Stage};

/// 50 Hz, rad/s, and a four-pole generator's rated speed.
pub(crate) const OMEGA: f64 = 2.0 * core::f64::consts::PI * 50.0;
const SPEED: f64 = OMEGA / 2.0;
/// Generators at scale 1, feeders each, buses a feeder.
const GENERATORS: usize = 4;
const FEEDERS: usize = 25;
pub(crate) const BUSES: usize = 50;
/// Steps between faults, steps a fault lasts, and steps before a tripped breaker is closed again.
const FAULT_EVERY: u64 = 120;
const FAULT_STEPS: u64 = 3;
const RECLOSE_AFTER: u64 = 240;

/// One feeder's layout: its two breakers, its fault point, and each bus's nodes with the indices of the line that
/// reaches it and of its load.
pub(crate) struct Feeder {
    pub(crate) breakers: [Handle<Breaker>; 2],
    pub(crate) fault: Handle<Fault>,
    pub(crate) buses: Vec<Bus>,
}

/// A grid's size: its stations, the feeders each has, and what stands along each.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Size {
    pub(crate) stations: usize,
    pub(crate) feeders: usize,
    pub(crate) street: Street,
}

/// One bus on a feeder.
#[derive(Clone, Copy)]
pub(crate) struct Bus {
    pub(crate) nodes: [Node; 4],
    pub(crate) line: usize,
    pub(crate) load: usize,
}

/// The grid's controls as saved: when each breaker opened, the fault schedule's draws, the fault on, and the trips.
pub(crate) type Controls = (Vec<Option<u64>>, Rng, Option<(usize, u64)>, usize);

/// The grid as a part.
pub(crate) struct Grid {
    pub(crate) net: usize,
    generators: Vec<Handle<Generator>>,
    pub(crate) breakers: Vec<Handle<Breaker>>,
    faults: Vec<Handle<Fault>>,
    /// Each feeder's layout.
    pub(crate) feeders: Vec<Feeder>,
    /// When each breaker was last seen open (step), for reclosing.
    opened: Vec<Option<u64>>,
    rng: Rng,
    applied: Option<(usize, u64)>,
    pub(crate) trips: usize,
    /// Whether it puts its own faults on (Scene D); the weather's scenes leave the faults to lightning.
    own_faults: bool,
}

/// `n` new electric nodes.
pub(crate) fn nodes<const N: usize>(net: &mut Network<Complex>) -> [Node; N] {
    [(); N].map(|()| net.node(Domain::Electric))
}

/// What stands along a feeder: its buses, and the least and most each phase of a bus takes, W.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Street {
    pub(crate) buses: usize,
    pub(crate) load: (f64, f64),
}

/// Scene D's.
const STREET: Street = Street { buses: BUSES, load: (500.0, 4000.0) };

/// One feeder from the low-voltage bus `lv` (a, b, c, earthed neutral) along `street`: its breakers, buses and loads,
/// and a fault point at its third bus, 90 m out, where a bolted fault passes the head breaker's magnetic release (at
/// 0.8 km the cable's loop of 0.34 Ω held it to 585 A).
pub(crate) fn feeder(
    net: &mut Network<Complex>,
    rng: &mut Rng,
    lv: [Node; 3],
    street: Street,
    breakers: &mut Vec<Handle<Breaker>>,
) -> Feeder {
    let (r, l) = (Ohms::new(0.193e-3 * 30.0), Henries::new(0.080e-3 * 30.0 / OMEGA));
    let phase = Volts::new(400.0 / libm::sqrt(3.0));
    let head: [Node; 3] = nodes(net);
    let [a, b, c] = lv;
    let [ha, hb, hc] = head;
    // Instantaneous releases at 7.5 In, inside a thermal-magnetic MCCB's 5 to 10 In.
    let first = net.add(Breaker::moulded_case([a, b, c, ha, hb, hc], Amps::new(250.0), Amps::new(1875.0)));
    breakers.push(first);
    let mut second = first;
    let mut at = [ha, hb, hc, Node::REFERENCE];
    let mut fault = None;
    let mut buses = Vec::with_capacity(street.buses);
    for k in 0..street.buses {
        if k == street.buses / 2 {
            let [pa, pb, pc, pn] = at;
            let [qa, qb, qc] = nodes(net);
            second = net.add(Breaker::moulded_case([pa, pb, pc, qa, qb, qc], Amps::new(125.0), Amps::new(937.5)));
            breakers.push(second);
            at = [qa, qb, qc, pn];
        }
        let next: [Node; 4] = nodes(net);
        let line = net.add(Line::new(&at, &next, r, l)).index();
        let power = [(); 3].map(|()| Watts::new(rng.range(street.load.0, street.load.1)));
        let load = net.add(Load::star(next, power, rng.range(0.85, 0.98), phase, OMEGA)).index();
        buses.push(Bus { nodes: next, line, load });
        if k == 2 {
            fault = Some(net.add(Fault::new(next)));
        }
        at = next;
    }
    let fault = fault.unwrap_or_else(|| net.add(Fault::new(at)));
    Feeder { breakers: [first, second], fault, buses }
}

impl Grid {
    pub(crate) fn add(stage: &mut Stage, k: u32, seed: u64) -> Self {
        Self::add_with(stage, k, seed, kn_net::Settings::default())
    }

    /// The same grid putting no faults on of its own: its breakers still trip and reclose.
    pub(crate) fn quiet(self) -> Self {
        Self { own_faults: false, ..self }
    }

    /// Each feeder's fault point, at its third bus.
    pub(crate) fn faults(&self) -> &[Handle<Fault>] {
        &self.faults
    }

    /// The grid, its network solved with `settings` (the gates solve it with exact latency and without).
    pub(crate) fn add_with(stage: &mut Stage, k: u32, seed: u64, settings: kn_net::Settings) -> Self {
        let stations = GENERATORS * usize::try_from(k.max(1)).unwrap_or(1);
        Self::add_sized(stage, Size { stations, feeders: FEEDERS, street: STREET }, seed, settings)
    }

    /// The grid of `size`.
    pub(crate) fn add_sized(stage: &mut Stage, size: Size, seed: u64, settings: kn_net::Settings) -> Self {
        let mut rng = Rng::new(seed ^ 0xD0D0);
        let mut c = Coupled::new(Network::<Complex>::new(settings));
        c.net.set_frequency(RadiansPerSecond::new(OMEGA));
        let (mut generators, mut breakers, mut feeders) = (Vec::new(), Vec::new(), Vec::new());
        for _ in 0..size.stations {
            let net = &mut c.net;
            let hv: [Node; 4] = nodes(net);
            let lv: [Node; 3] = nodes(net);
            let emf = Volts::new(690.0 / libm::sqrt(3.0));
            let rating = VoltAmperes::new(1e6);
            let g = Generator::new(hv, rating, Volts::new(690.0), 4, RadiansPerSecond::new(SPEED), 0.12, emf);
            generators.push(net.add(g));
            let [ha, hb, hc, _] = hv;
            let [la, lb, lc] = lv;
            let t = [ha, hb, hc, la, lb, lc, Node::REFERENCE];
            net.add(Transformer::dyn11(t, rating, Volts::new(690.0), Volts::new(400.0), 0.06, 0.01, OMEGA));
            for _ in 0..size.feeders {
                feeders.push(feeder(net, &mut rng, lv, size.street, &mut breakers));
            }
        }
        stage.ac.push(c);
        Self::of(stage.ac.len() - 1, generators, breakers, feeders, rng)
    }

    /// The controls of the grid at `stage.ac[net]`: its generators turned, a fault put on one of `feeders` every half
    /// second (drawn from `rng`), and the `breakers` it trips closed again.
    pub(crate) fn of(
        net: usize,
        generators: Vec<Handle<Generator>>,
        breakers: Vec<Handle<Breaker>>,
        feeders: Vec<Feeder>,
        rng: Rng,
    ) -> Self {
        let opened = vec![None; breakers.len()];
        let faults = feeders.iter().map(|f| f.fault).collect();
        Self { net, generators, breakers, faults, feeders, opened, rng, applied: None, trips: 0, own_faults: true }
    }

    /// Its controls' state, for a scene that saves them (its network is saved with its stage).
    pub(crate) fn controls(&self) -> Controls {
        (self.opened.clone(), self.rng.clone(), self.applied, self.trips)
    }

    /// Reads [`Grid::controls`]' state back; false, changing nothing, if it is another grid's.
    pub(crate) fn set_controls(&mut self, (opened, rng, applied, trips): Controls) -> bool {
        let same = opened.len() == self.opened.len();
        if same {
            (self.opened, self.rng, self.applied, self.trips) = (opened, rng, applied, trips);
        }
        same
    }
}

impl Part for Grid {
    fn control(&mut self, stage: &mut Stage, _: f64, step: u64) -> bool {
        let Some(c) = stage.ac.get_mut(self.net) else { return false };
        let net = &mut c.net;
        let turning = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(SPEED) };
        for &g in &self.generators {
            net.set_motion(g, turning);
        }
        let mut changed = false;
        // Breakers the last step opened are closed again after a while.
        for (b, opened) in self.breakers.iter().zip(&mut self.opened) {
            let Some(breaker) = net.get_mut(*b) else { continue };
            match (*opened, breaker.closed()) {
                (None, false) => {
                    *opened = Some(step);
                    self.trips += 1;
                    changed = true;
                }
                (Some(when), false) if step >= when + RECLOSE_AFTER => {
                    breaker.close();
                    *opened = None;
                    changed = true;
                }
                (Some(_), true) => *opened = None,
                _ => {}
            }
        }
        if let Some((f, until)) = self.applied
            && step >= until
        {
            if let Some(fault) = self.faults.get(f).and_then(|&h| net.get_mut(h)) {
                fault.kind = FaultKind::None;
            }
            self.applied = None;
            changed = true;
        }
        if self.own_faults && step > 0 && step.is_multiple_of(FAULT_EVERY) && self.applied.is_none() {
            let f = self.rng.below(self.faults.len().max(1));
            let kind = if self.rng.chance(0.7) { FaultKind::LineToEarth } else { FaultKind::ThreePhase };
            if let Some(fault) = self.faults.get(f).and_then(|&h| net.get_mut(h)) {
                fault.kind = kind;
                self.applied = Some((f, step + FAULT_STEPS));
                changed = true;
            }
        }
        changed
    }

    fn counts(&self) -> (usize, usize, usize, usize) {
        (0, 0, 0, 0)
    }

    fn status(&self, _: &Stage) -> String {
        format!("{} breaker trips", self.trips)
    }
}

impl crate::archipelago::Movable for Grid {
    fn renumber(&mut self, _: usize, ac: usize, _: &kn_physics::Absorbed) {
        self.net += ac;
    }
}

/// Scene D at scale `k`.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(coupled_world());
    let grid = Grid::add(&mut stage, k, seed);
    Composite::new(stage, vec![Box::new(grid)], 4)
}
