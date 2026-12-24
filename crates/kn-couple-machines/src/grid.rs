//! The machines on the grid by the Norton handoff (`kn_net_core::Norton`; `consistency.md` §2; `machines.md` §9.2
//! question 2): a pack and a synchronous machine keep their own states and hand the network, each step, their Norton
//! equivalent; after the step they read their terminals back and advance.
//!
//! - **A pack** ([`PackLink`]) is its Thevenin line over the step (`Pack::companion`: `E_eq − R_eq I` at the step's
//!   end), so the current the network solves is the one the cells advance with and the terminal voltage the network
//!   holds is the one the pack reports. Open contactors or a frozen cell leave it open.
//! - **A synchronous machine** ([`GeneratorLink`]) is its sub-transient EMF behind `R_a + j ω L″` in each phase, star
//!   connected (`SyncMachine::emf`, `impedance`), at the network's frequency. The machine holds its step's end's
//!   current implicitly and needs `∂I/∂E″`, the change in its current per volt of its own EMF with the rest of the
//!   network held (`decisions.md` §199: `Y″ (1 − Y″/ΣY)` on one bus). The link asks the network for it from the step's
//!   own factorisation (`Network::response`): a forward-sequence volt more in every phase pushes `Y″ phase(k)` more out
//!   of terminal `k`, the terminals move by `Δv`, and the current changes by `Y″ (phase(k) − (Δv_k − Δv_star))`.
//!
//! Each step: `before` (stamp), the network's step, then `after` (read back and advance). The pack's and the machine's
//! own laws are unchanged: a pack on a resistor through the link is the pack stepped with the current it carries, and
//! AC-09's sharing through the link on `kn-net-ac`'s load is the hand calculation's (tests).

use kn_electric_machine::synchronous::SyncMachine;
use kn_electric_machine::synchronous::machine::{forward, phase};
use kn_math::Complex;
use kn_net_core::{Handle, Network, Node, Norton, NortonEquivalent};
use kn_storage::pack::Pack;
use kn_units::{Amps, Ohms, Seconds, Volts};

/// A pack on a DC network between two nodes.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct PackLink {
    handle: Handle<Norton<f64>>,
}

/// What a pack's terminals carried over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PackReading {
    /// The current out of its positive terminal (discharge positive).
    pub current: Amps,
    /// Its terminal voltage at the step's end, as the pack reports it.
    pub voltage: Volts,
    /// Its terminal voltage at the step's end, as the network solved it (positive terminal less negative).
    pub network: Volts,
}

impl PackLink {
    /// A pack between `positive` and `negative` on `net`, open until its first `before`.
    pub fn new(net: &mut Network<f64>, positive: Node, negative: Node) -> Self {
        Self { handle: net.add(Norton::new(&[positive, negative])) }
    }

    /// Its element on the network.
    #[must_use]
    pub const fn handle(&self) -> Handle<Norton<f64>> {
        self.handle
    }

    /// Before the network's step: stamps the pack's Thevenin line over `dt`, or nothing while it is open.
    pub fn before(&self, net: &mut Network<f64>, pack: &mut Pack, dt: Seconds) {
        self.stamp(net, pack.stamp(dt));
    }

    /// Before the network's step: stamps any store's Thevenin line there in a pack's place, a string of supercapacitors' for one, or nothing.
    pub fn stamp(&self, net: &mut Network<f64>, line: Option<(Volts, Ohms)>) {
        let equivalent = line
            .and_then(|(e, r)| NortonEquivalent::thevenin(e.value(), r.value()))
            .unwrap_or_else(|| NortonEquivalent::open(2));
        if let Some(n) = net.get_mut(self.handle) {
            n.set(equivalent);
        }
    }

    /// After the network's step: advances the pack over `dt` with the current the network gave it.
    pub fn after(&self, net: &Network<f64>, pack: &mut Pack, dt: Seconds) -> PackReading {
        let element = net.get(self.handle);
        let current = self.current(net);
        let network = element.map_or(0.0, |n| {
            let v = n.potentials();
            v.first().copied().unwrap_or(0.0) - v.get(1).copied().unwrap_or(0.0)
        });
        let voltage = pack.advance(current, dt);
        PackReading { current, voltage, network: Volts::new(network) }
    }

    /// The current out of its positive terminal over the last step.
    #[must_use]
    pub fn current(&self, net: &Network<f64>) -> Amps {
        let current = net.get(self.handle).and_then(|n| n.currents().first().copied()).unwrap_or(0.0);
        Amps::new(if current.is_finite() { current } else { 0.0 })
    }
}

/// A synchronous machine's stator on a three-phase network: terminals a, b, c and its star point.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct GeneratorLink {
    handle: Handle<Norton<Complex>>,
    /// Each phase's admittance `1 / (R_a + j ω L″)` at the last stamp.
    admittance: Complex,
}

/// What a machine's terminals carried over a step (RMS phasors in the network's frame).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Terminal {
    /// Each phase's voltage to the star point.
    pub voltages: [Complex; 3],
    /// Each phase's current out of its terminal.
    pub currents: [Complex; 3],
    /// The change in its forward current per volt of its own EMF, the rest of the network held (siemens).
    pub sensitivity: Complex,
}

impl Terminal {
    /// The real and reactive power out of its terminals (W, var).
    #[must_use]
    pub fn power(&self) -> (f64, f64) {
        let s = self.voltages.iter().zip(&self.currents).fold(Complex::ZERO, |s, (&v, &i)| s + v * i.conj());
        (s.re, s.im)
    }

    /// The forward-sequence terminal voltage's magnitude (phase to star, RMS).
    #[must_use]
    pub fn voltage(&self) -> f64 {
        forward(&self.voltages).abs()
    }
}

impl GeneratorLink {
    /// A machine on `terminals` (a, b, c, star) of `net`, open until its first `before`. Its part of the network keeps
    /// its factorisation at the answer for the sensitivity (`Norton::sensitive`).
    pub fn new(net: &mut Network<Complex>, terminals: [Node; 4]) -> Self {
        Self { handle: net.add(Norton::new(&terminals).sensitive()), admittance: Complex::ZERO }
    }

    /// Its element on the network.
    #[must_use]
    pub const fn handle(&self) -> Handle<Norton<Complex>> {
        self.handle
    }

    /// Before the network's step: stamps the machine's EMFs behind its sub-transient impedance at the network's
    /// frequency. The machine's motion must be set first (`SyncMachine::set_motion`).
    pub fn before(&mut self, net: &mut Network<Complex>, machine: &SyncMachine) {
        let (r, l) = machine.impedance();
        let z = Complex::new(r.value(), net.frequency().value() * l.value());
        let mut equivalent = NortonEquivalent::open(4);
        self.admittance = Complex::ZERO;
        if z.abs() > 0.0 && z.re.is_finite() && z.im.is_finite() {
            let y = Complex::ONE / z;
            self.admittance = y;
            for (k, e) in machine.emf().into_iter().enumerate() {
                equivalent.add_branch(k, 3, y);
                equivalent.add_source(k, 3, e * y);
            }
        }
        if let Some(n) = net.get_mut(self.handle) {
            n.set(equivalent);
        }
    }

    /// After the network's step: reads the terminals and the sensitivity, and advances the machine's flux states over
    /// `dt` with its field held at `efd` (per unit).
    pub fn after(&self, net: &Network<Complex>, machine: &mut SyncMachine, efd: f64, dt: Seconds) -> Terminal {
        let terminal = self.read(net);
        machine.commit(&terminal.currents, efd, dt, terminal.sensitivity);
        terminal
    }

    /// The terminals and the sensitivity at the last step, without advancing the machine.
    #[must_use]
    pub fn read(&self, net: &Network<Complex>) -> Terminal {
        let (mut voltages, mut currents) = ([Complex::ZERO; 3], [Complex::ZERO; 3]);
        if let Some(n) = net.get(self.handle) {
            let v = n.potentials();
            let star = v.get(3).copied().unwrap_or(Complex::ZERO);
            let i = n.currents();
            for k in 0..3 {
                if let (Some(vk), Some(ik)) = (voltages.get_mut(k), currents.get_mut(k)) {
                    *vk = v.get(k).copied().unwrap_or(Complex::ZERO) - star;
                    *ik = i.get(k).copied().unwrap_or(Complex::ZERO);
                }
            }
        }
        Terminal { voltages, currents, sensitivity: self.sensitivity(net) }
    }

    /// `∂I/∂E″` for a forward-sequence volt in every phase, from the step's factorisation; the machine's own
    /// admittance (a stiff bus) where the network cannot give it.
    fn sensitivity(&self, net: &Network<Complex>) -> Complex {
        let y = self.admittance;
        let injection: [Complex; 4] = core::array::from_fn(|k| if k < 3 { y * phase(k) } else { Complex::ZERO });
        let mut dv = Vec::with_capacity(4);
        if !net.response(self.handle, &injection, &mut dv) {
            return y;
        }
        let star = dv.get(3).copied().unwrap_or(Complex::ZERO);
        let di: [Complex; 3] =
            core::array::from_fn(|k| y * (phase(k) - (dv.get(k).copied().unwrap_or(Complex::ZERO) - star)));
        let k = forward(&di);
        if k.re.is_finite() && k.im.is_finite() { k } else { y }
    }
}

#[cfg(test)]
mod tests;
