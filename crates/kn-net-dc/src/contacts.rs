//! Contacts that move: a slip ring under its brush, and a plug that was not pushed home (`docs/catalogue/electrical-protection.md`, `slip_ring`;
//! `electrical.md`, `connector`).
//!
//! **A brush** on its ring drops some tenths of a volt whatever its current (Shobert, *Carbon Brushes*, 1965, ch. 4): a resistance while that is
//! small, `V₀/i` past it. Dirt lies on the ring in patches, each where it is, so a brush loses its ring at the same angles every turn: a
//! brush is wider than a patch, and only a whole width of dirt under it opens the circuit.
//!
//! **A plug** sits in its socket by the friction of its seals and pins, and its latch keeps it there. With the latch not caught it stays put on a
//! smooth road; a jolt over `F/m` slides it, its harness's pull sees that it slides out more than in, and where its pins end it makes and breaks
//! with every bump. What it slides also frets its plating: tin's resistance grows tenfold over some ten thousand small strokes (Antler, "Survey
//! of contact fretting in electrical connectors", *IEEE Trans. CHMT* 8, 1985).

use core::f64::consts::TAU;

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};
use kn_units::{Amps, Kilograms, Meters, MetersPerSecondSquared, Newtons, Ohms, Radians, Seconds, Volts};

/// What an open contact still conducts, S.
const OPEN: f64 = 1e-9;
/// The pieces a ring is looked at in.
const PIECES: u32 = 64;

/// A brush on its ring. Terminals: the ring's lead and the brush's.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SlipRing {
    terminals: [Node; 2],
    /// The drop at its rated current and over, V, and the current it comes in at, A.
    drop: (f64, f64),
    /// How many pieces of its ring a brush covers.
    covers: u32,
    /// The turning, rad, that wears a brush out, and the share of it gone.
    life: f64,
    worn: f64,
    /// Which pieces are dirty.
    dirt: u64,
    share: f64,
    angle: f64,
    current: f64,
    breaks: u32,
    touching: bool,
}

/// The piece's place in the order they get dirty in: a permutation of 0 to 63 (an odd multiplier's, so no two are alike).
const fn turn_of(piece: u32) -> u32 {
    (piece.wrapping_mul(37).wrapping_add(11)) % PIECES
}

impl SlipRing {
    /// One that drops `drop` at `rated` and more, its brush covering `width` of a turn, worn out after `life` of turning.
    #[must_use]
    pub fn new(terminals: [Node; 2], drop: Volts, rated: Amps, width: f64, life: Radians) -> Self {
        let pieces = (1..=PIECES).take_while(|k| f64::from(*k) <= width * f64::from(PIECES) + 0.5).last();
        Self {
            terminals,
            drop: (drop.value(), kn_math::det::max(rated.value(), 1e-6)),
            covers: pieces.unwrap_or(1),
            life: kn_math::det::max(life.value(), 1e-6),
            worn: 0.0,
            dirt: 0,
            share: 0.0,
            angle: 0.0,
            current: 0.0,
            breaks: 0,
            touching: true,
        }
    }

    /// Lets dirt lie on `share` of its ring.
    pub fn foul(&mut self, share: f64) {
        self.share = kn_math::det::clamp(share, 0.0, 1.0);
        let dirty = |k: &u32| f64::from(turn_of(*k)) + 0.5 < self.share * f64::from(PIECES);
        self.dirt = (0..PIECES).filter(dirty).fold(0, |d, k| d | 1 << k);
    }

    /// The share of its ring that is dirty, and of its brush that is gone.
    #[must_use]
    pub const fn harm(&self) -> (f64, f64) {
        (self.share, self.worn)
    }

    /// Cleans its ring and fits a new brush.
    pub fn renew(&mut self) {
        self.foul(0.0);
        self.worn = 0.0;
    }

    /// Turns its ring by `by`, before a step.
    pub fn turn(&mut self, by: Radians) {
        self.angle = libm::fmod(self.angle + by.value(), TAU);
        if self.angle < 0.0 {
            self.angle += TAU;
        }
        self.worn = kn_math::det::min(self.worn + by.value().abs() / self.life, 1.0);
    }

    /// The share of its brush on clean metal.
    #[must_use]
    pub fn bears(&self) -> f64 {
        if self.worn >= 1.0 {
            return 0.0;
        }
        let place = self.angle / TAU * f64::from(PIECES);
        let first = (0..PIECES).take_while(|k| f64::from(*k) <= place).last().unwrap_or(0);
        let clean = (0..self.covers).filter(|k| self.dirt >> ((first + k) % PIECES) & 1 == 0).count();
        (0..clean).fold(0.0, |s, _| s + 1.0) / f64::from(self.covers)
    }

    /// How many times it has lost its ring.
    #[must_use]
    pub const fn breaks(&self) -> u32 {
        self.breaks
    }

    /// The current from its ring to its brush at the last commit.
    #[must_use]
    pub const fn current(&self) -> Amps {
        Amps::new(self.current)
    }

    fn admittance(&self) -> f64 {
        let (volts, rated) = self.drop;
        kn_math::det::max(self.bears() * kn_math::det::max(self.current.abs(), rated) / volts, OPEN)
    }
}

impl Element<f64> for SlipRing {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.admittance();
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1)), g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.current = self.admittance() * (at(v, 0) - at(v, 1));
        let touches = self.bears() > 0.0;
        self.breaks += u32::from(self.touching && !touches);
        self.touching = touches;
    }
}

/// What a plug is: its mass with the harness that hangs on it, the friction it sits by, its harness's pull, how far its pins wipe in and its
/// latch's slack.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlugSpec {
    /// The mass that a jolt acts on.
    pub mass: Kilograms,
    /// Its seals' and pins' friction.
    pub friction: Newtons,
    /// Its harness's pull outward.
    pub pull: Newtons,
    /// How far a pin wipes along its socket, pushed home.
    pub wipe: Meters,
    /// The play its latch leaves it.
    pub slack: Meters,
}

impl PlugSpec {
    /// A sealed two-row plug of a vehicle's loom (estimates of the class: 30 to 60 N to push home, of which its seal keeps a fifth).
    pub const LOOM: Self = Self {
        mass: Kilograms::new(0.15),
        friction: Newtons::new(9.0),
        pull: Newtons::new(2.0),
        wipe: Meters::new(0.003),
        slack: Meters::new(1e-4),
    };
}

/// How far it slides, m, before its plating has fretted to twice its resistance: a thousand strokes of 50 µm each way.
const FRETS: f64 = 0.1;

/// One pin of a plug in its socket. Terminals: its two leads.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Plug {
    terminals: [Node; 2],
    spec: PlugSpec,
    resistance: f64,
    latched: bool,
    /// How far it stands out, m, and its speed, m/s.
    out: f64,
    speed: f64,
    slid: f64,
    current: f64,
    breaks: u32,
}

impl Plug {
    /// One pushed home and latched, of `resistance` a pin.
    #[must_use]
    pub const fn new(terminals: [Node; 2], spec: PlugSpec, resistance: Ohms) -> Self {
        let resistance = resistance.value();
        Self { terminals, spec, resistance, latched: true, out: 0.0, speed: 0.0, slid: 0.0, current: 0.0, breaks: 0 }
    }

    /// Pushes it home till its latch clicks, or leaves it `short` of that with its latch not caught.
    pub const fn push(&mut self, short: Option<Meters>) {
        self.speed = 0.0;
        (self.latched, self.out) = match short {
            Some(s) => (false, s.value()),
            None => (true, 0.0),
        };
    }

    /// Whether its latch has caught, and how far it stands out.
    #[must_use]
    pub const fn stands(&self) -> (bool, Meters) {
        (self.latched, Meters::new(self.out))
    }

    /// Whether its pin reaches.
    #[must_use]
    pub const fn makes(&self) -> bool {
        self.out < self.spec.wipe.value()
    }

    /// How many times it has parted.
    #[must_use]
    pub const fn breaks(&self) -> u32 {
        self.breaks
    }

    /// Its pin's resistance, its plating fretted.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(self.resistance * (1.0 + kn_math::det::min(self.slid / FRETS, 99.0)))
    }

    /// The current through it at the last commit.
    #[must_use]
    pub const fn current(&self) -> Amps {
        Amps::new(self.current)
    }

    /// Shakes what its socket is on by `jolt` along it, outward positive for the plug, over `dt`.
    pub fn shake(&mut self, jolt: MetersPerSecondSquared, dt: Seconds) {
        let s = self.spec;
        let (mass, friction) = (s.mass.value(), s.friction.value());
        let made = self.makes();
        // Out of its socket nothing holds it back but its harness, and it hangs there.
        let end = 1.5 * s.wipe.value();
        let push = mass * jolt.value() + s.pull.value();
        let dt = dt.value();
        let free = self.speed + dt * push / mass;
        let grip = dt * friction / mass;
        self.speed = if free.abs() <= grip { 0.0 } else { free - grip * free.signum() };
        let to = self.out + dt * self.speed;
        let limit = if self.latched { s.slack.value() } else { end };
        let stopped = kn_math::det::clamp(to, 0.0, limit);
        if stopped != to {
            self.speed = 0.0;
        }
        self.slid += (stopped - self.out).abs();
        self.out = stopped;
        self.breaks += u32::from(made && !self.makes());
    }

    fn admittance(&self) -> f64 {
        if self.makes() { 1.0 / self.resistance().value() } else { OPEN }
    }
}

impl Element<f64> for Plug {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = self.admittance();
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1)), g);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.current = self.admittance() * (at(v, 0) - at(v, 1));
    }
}

#[cfg(test)]
mod tests {
    use kn_net_core::{Domain, Network, Node};
    use kn_units::{Amps, Meters, MetersPerSecondSquared, Ohms, Radians, Seconds, Volts};

    use super::{PIECES, Plug, PlugSpec, SlipRing, turn_of};
    use crate::{Battery, Resistor};

    fn source(a: Node) -> Battery {
        Battery::lead_acid(a, Node::REFERENCE, 12, Ohms::new(1e-6), kn_units::Coulombs::from_amp_hours(1e6))
    }

    const DT: Seconds = Seconds::new(1.0 / 240.0);
    const TURN: f64 = core::f64::consts::TAU;

    #[test]
    fn every_piece_has_a_turn_of_its_own() {
        let mut turns: Vec<u32> = (0..PIECES).map(turn_of).collect();
        turns.sort_unstable();
        assert!(turns.into_iter().eq(0..PIECES));
    }

    /// Clean it drops its 0.2 V at 10 A and at 40; a third of its ring dirty it keeps its circuit, its brush wider than a patch; nearly all of it
    /// dirty it loses it so many times a turn, the same each turn; and its brush gone, for good.
    #[test]
    fn a_dirty_ring_breaks_its_circuit_every_turn() {
        let ring = |amps: f64, dirt: f64, turns: f64| {
            let mut net = Network::<f64>::default();
            let [a, b] = [(); 2].map(|()| net.node(Domain::Electric));
            net.add(source(a));
            let r = net.add(SlipRing::new([a, b], Volts::new(0.2), Amps::new(5.0), 0.05, Radians::new(1e6)));
            net.add(Resistor::new(b, Node::REFERENCE, Ohms::new(24.0 / amps)));
            net.get_mut(r).unwrap().foul(dirt);
            let mut drops = Vec::new();
            for _ in 0..480 {
                net.get_mut(r).unwrap().turn(Radians::new(turns * TURN / 480.0));
                net.step(DT).unwrap();
                drops.push(net.potential(a) - net.potential(b));
            }
            (drops, net.get(r).unwrap().breaks())
        };
        for amps in [10.0, 40.0] {
            let (drops, breaks) = ring(amps, 0.0, 1.0);
            assert!((drops[479] - 0.2).abs() < 0.01 && breaks == 0, "{}", drops[479]);
        }
        assert_eq!(ring(10.0, 0.33, 1.0).1, 0);
        let (once, twice) = (ring(10.0, 0.85, 1.0).1, ring(10.0, 0.85, 2.0).1);
        println!("{once} breaks in a turn, {twice} in two");
        assert!(once > 2 && twice.abs_diff(2 * once) <= 1);
        let mut worn = SlipRing::new([Node::REFERENCE; 2], Volts::new(0.2), Amps::new(5.0), 0.05, Radians::new(10.0));
        worn.turn(Radians::new(11.0));
        assert!(worn.bears() == 0.0 && worn.harm().1 == 1.0);
    }

    /// A sine of `jolt` at 20 Hz for `seconds`.
    fn shaken(plug: &mut Plug, jolt: f64, seconds: f64) {
        let mut t = 0.0;
        while t < seconds {
            plug.shake(MetersPerSecondSquared::new(jolt * (TURN * 20.0 * t).sin()), DT);
            t += DT.value();
        }
    }

    /// Its friction over its mass is 60 m/s², less its harness's 13 outward: latched it keeps its circuit through 100 m/s². Not latched it
    /// stands through 30, and through 70 walks out and parts, for good in time.
    #[test]
    fn a_plug_not_latched_walks_out() {
        let plug = || Plug::new([Node::REFERENCE; 2], PlugSpec::LOOM, Ohms::new(0.005));
        let mut latched = plug();
        shaken(&mut latched, 100.0, 600.0);
        assert!(latched.makes() && latched.breaks() == 0 && latched.resistance().value() > 0.01, "it frets");
        let mut loose = plug();
        loose.push(Some(Meters::new(0.002)));
        shaken(&mut loose, 30.0, 60.0);
        assert!(loose.makes() && loose.stands() == (false, Meters::new(0.002)));
        shaken(&mut loose, 70.0, 60.0);
        println!("{:?}, {} breaks", loose.stands(), loose.breaks());
        assert!(loose.breaks() > 0 && !loose.makes());
        loose.push(None);
        assert!(loose.makes() && loose.stands().0);
    }
}
