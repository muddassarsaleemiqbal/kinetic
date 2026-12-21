//! A residual-current device (an RCCB, IEC 61008-1, or the residual part of an RCBO, IEC 61009-1): two or four
//! poles that pass the circuit's conductors, phases and neutral, through one core. The core reads the phasor sum of
//! their currents, the residual, which is what leaks to earth on the far side; past the law's pickup for the law's
//! time ([`Residual`]) the device opens every pole. A breaker beside it clears overcurrents; this clears the earth
//! fault too small for a breaker, a TT system's (validation AC-12 (b)) or a hand on a live part.

use kn_math::Complex;
use kn_units::{Amps, Ohms, Seconds};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};
use kn_net_protection::Residual;

/// A residual-current device. Terminals: the poles' line side in order, then their load side in the same order.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ResidualCurrentDevice {
    terminals: Vec<Node>,
    law: Residual,
    contact: Ohms,
    closed: bool,
    residual: Complex,
    over: Seconds,
    tripped: bool,
}

impl ResidualCurrentDevice {
    /// A device whose poles run from `line[k]` to `load[k]` (two for a phase and its neutral, four for three phases
    /// and the neutral; more past four are left out), opening by `law`, closed.
    #[must_use]
    pub fn new(line: &[Node], load: &[Node], law: Residual) -> Self {
        let poles = line.len().min(load.len()).min(4);
        let mut terminals: Vec<Node> = line.iter().take(poles).copied().collect();
        terminals.extend(load.iter().take(poles));
        Self {
            terminals,
            law,
            contact: Ohms::new(5e-5),
            closed: true,
            residual: Complex::ZERO,
            over: Seconds::ZERO,
            tripped: false,
        }
    }

    fn poles(&self) -> usize {
        self.terminals.len() / 2
    }

    /// Whether it is closed.
    #[must_use]
    pub fn closed(&self) -> bool {
        self.closed
    }

    /// Whether its residual release opened it (rather than a hand).
    #[must_use]
    pub fn tripped(&self) -> bool {
        self.tripped
    }

    /// Opens it by hand (its test button opens it by a residual).
    pub fn open(&mut self) {
        self.closed = false;
    }

    /// Closes it, resetting a trip.
    pub fn close(&mut self) {
        self.closed = true;
        self.tripped = false;
        self.over = Seconds::ZERO;
    }

    /// Its law.
    #[must_use]
    pub fn law(&self) -> Residual {
        self.law
    }

    /// The residual current through its core at the last step (RMS).
    #[must_use]
    pub fn residual(&self) -> Amps {
        Amps::new(self.residual.abs())
    }

    fn admittance(&self) -> Complex {
        if self.closed { Complex::real(1.0 / self.contact.value()) } else { Complex::ZERO }
    }
}

impl Element<Complex> for ResidualCurrentDevice {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let (y, n) = (self.admittance(), self.poles());
        for k in 0..n {
            between(flows, jac, 2 * n, (k, k + n), (at(v, k) - at(v, k + n)) * y, y);
        }
    }

    // Exact latency: its stamp reads whether it is closed; its contact is fixed.
    fn stamp_key(&self) -> Option<u64> {
        Some(u64::from(self.closed))
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let (y, n) = (self.admittance(), self.poles());
        self.residual = (0..n).fold(Complex::ZERO, |sum, k| sum + (at(v, k) - at(v, k + n)) * y);
        if !self.closed {
            return;
        }
        let Some(time) = self.law.time(self.residual()) else {
            self.over = Seconds::ZERO;
            return;
        };
        self.over += ctx.dt;
        // Within a thousandth of a step of its time, so a time that is a whole number of steps is met in that step.
        if self.over.value() >= time.value() - 1e-3 * ctx.dt.value() {
            self.closed = false;
            self.tripped = true;
        }
    }
}
