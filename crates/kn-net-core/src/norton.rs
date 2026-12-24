//! The Norton handoff (`consistency.md` §2; `machines.md` §9.2 question 2; `lod-networks.md` §4): a device the
//! network cannot stamp itself (a cell-by-cell pack, an inverter, a synchronous machine with its flux states, or a
//! far network reduced to its ports) hands the network, each step, a multi-port Norton equivalent of itself: the
//! flows into its terminals as an affine function of their potentials,
//!
//! ```text
//! f = Y v − I
//! ```
//!
//! with `Y` its admittance between terminals and `I` the current its sources push out of each terminal into its node
//! (Norton's theorem; Ho, Ruehli & Brennan 1975's companion stamp of a linear multi-port). The same struct serves DC
//! (`f64`), AC phasors (`Complex`), hydraulic and thermal ports. The device's own model owns its state: after the solve
//! it reads its terminal potentials back ([`Norton::potentials`]) and steps itself; the network's sensitivity of those
//! potentials to the device's own currents, for a device that must hold its step's end's current implicitly, is
//! [`crate::Network::response`].

use crate::Scalar;
use crate::element::{Branch, Ctx, Element, Node};
use crate::stamp::{add, at};

/// The one branch of a two-terminal device.
const PAIR: [Branch; 1] = [Branch::Pair(0, 1)];

/// A multi-port Norton equivalent: `n` terminals, `f = Y v − I` (flows into the device).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(bound(serialize = "S: serde::Serialize", deserialize = "S: serde::de::DeserializeOwned"))]
pub struct NortonEquivalent<S> {
    size: usize,
    /// `Y`, row-major, `n × n`.
    admittance: Vec<S>,
    /// `I`, the current pushed out of each terminal.
    current: Vec<S>,
}

impl<S: Scalar> NortonEquivalent<S> {
    /// An equivalent of `size` terminals that carries nothing (an open device).
    #[must_use]
    pub fn open(size: usize) -> Self {
        Self { size, admittance: vec![S::ZERO; size * size], current: vec![S::ZERO; size] }
    }

    /// Two terminals: a source pushing `current` out of terminal 0 and back in at terminal 1, behind `admittance`
    /// between them.
    #[must_use]
    pub fn two_terminal(admittance: S, current: S) -> Self {
        let mut e = Self::open(2);
        e.add_branch(0, 1, admittance);
        e.add_source(0, 1, current);
        e
    }

    /// Two terminals from a Thevenin line: `emf` from terminal 1 to terminal 0 behind `impedance`. `None` for an
    /// impedance of zero (no Norton form) or one that is not finite.
    #[must_use]
    pub fn thevenin(emf: S, impedance: S) -> Option<Self> {
        if impedance.magnitude() <= 0.0 || !impedance.finite() {
            return None;
        }
        let y = S::ONE / impedance;
        Some(Self::two_terminal(y, emf * y))
    }

    /// Its terminals.
    #[must_use]
    pub const fn size(&self) -> usize {
        self.size
    }

    /// `Y[i][j]`, zero out of range.
    #[must_use]
    pub fn admittance(&self, i: usize, j: usize) -> S {
        if i < self.size && j < self.size { at(&self.admittance, i * self.size + j) } else { S::ZERO }
    }

    /// `I[i]`, zero out of range.
    #[must_use]
    pub fn current(&self, i: usize) -> S {
        at(&self.current, i)
    }

    /// Clears it to an open device, its size kept.
    pub fn clear(&mut self) {
        self.admittance.iter_mut().for_each(|y| *y = S::ZERO);
        self.current.iter_mut().for_each(|c| *c = S::ZERO);
    }

    /// Adds an admittance `y` between terminals `a` and `b` (a branch), ignoring a terminal out of range.
    pub fn add_branch(&mut self, a: usize, b: usize, y: S) {
        if a >= self.size || b >= self.size || a == b {
            return;
        }
        let n = self.size;
        add(&mut self.admittance, a * n + a, y);
        add(&mut self.admittance, b * n + b, y);
        add(&mut self.admittance, a * n + b, S::ZERO - y);
        add(&mut self.admittance, b * n + a, S::ZERO - y);
    }

    /// Adds `y` to `Y[i][j]` alone (a coupling between ports that is not a branch).
    pub fn add_admittance(&mut self, i: usize, j: usize, y: S) {
        if i < self.size && j < self.size {
            add(&mut self.admittance, i * self.size + j, y);
        }
    }

    /// Adds a source pushing `current` out of terminal `out` and back in at terminal `back`.
    pub fn add_source(&mut self, out: usize, back: usize, current: S) {
        if out < self.size && back < self.size {
            add(&mut self.current, out, current);
            add(&mut self.current, back, S::ZERO - current);
        }
    }

    /// The flows into its terminals at potentials `v`, `Y v − I`.
    pub fn flows(&self, v: &[S], out: &mut [S]) {
        let rows = self.admittance.chunks_exact(self.size.max(1));
        for ((f, row), &source) in out.iter_mut().zip(rows).zip(&self.current) {
            *f = row.iter().zip(v).fold(S::ZERO - source, |sum, (&y, &x)| sum + y * x);
        }
    }

    /// Whether it is one two-terminal branch of a real admittance not below zero (a battery's Thevenin line, a DC
    /// link's), which it then declares ([`Branch::Pair`]).
    fn is_pair(&self) -> bool {
        if self.size != 2 {
            return false;
        }
        let [g, ab, ba, bb] =
            [self.admittance(0, 0), self.admittance(0, 1), self.admittance(1, 0), self.admittance(1, 1)];
        let [re, im] = g.parts();
        im == 0.0
            && re >= 0.0
            && ab == S::ZERO - g
            && ba == ab
            && bb == g
            && self.current(1) == S::ZERO - self.current(0)
    }
}

/// A device on the network through its Norton equivalent: linear in its terminal potentials over each step, its
/// equivalent set by the device's own model before the solve.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
#[serde(bound(serialize = "S: serde::Serialize", deserialize = "S: serde::de::DeserializeOwned"))]
pub struct Norton<S> {
    terminals: Vec<Node>,
    equivalent: NortonEquivalent<S>,
    pair: bool,
    potentials: Vec<S>,
    sensitive: bool,
}

impl<S: Scalar> Norton<S> {
    /// A device on `terminals` (one a terminal of the equivalent), open until its equivalent is set.
    #[must_use]
    pub fn new(terminals: &[Node]) -> Self {
        let n = terminals.len();
        let equivalent = NortonEquivalent::open(n);
        Self {
            terminals: terminals.to_vec(),
            pair: equivalent.is_pair(),
            equivalent,
            potentials: vec![S::ZERO; n],
            sensitive: false,
        }
    }

    /// The same, its part of the network solved with its factorisation kept at the answer, so the device can ask
    /// [`crate::Network::response`] for its sensitivity each step (a synchronous machine holding its current
    /// implicitly). It is then never solved by the radial elimination.
    #[must_use]
    pub fn sensitive(mut self) -> Self {
        self.sensitive = true;
        self
    }

    /// Sets its equivalent for the next solve. One of another size than its terminals is ignored.
    pub fn set(&mut self, equivalent: NortonEquivalent<S>) {
        if equivalent.size == self.terminals.len() {
            self.pair = equivalent.is_pair();
            self.equivalent = equivalent;
        }
    }

    /// Its equivalent.
    #[must_use]
    pub const fn equivalent(&self) -> &NortonEquivalent<S> {
        &self.equivalent
    }

    /// Its terminal potentials at the last commit.
    #[must_use]
    pub fn potentials(&self) -> &[S] {
        &self.potentials
    }

    /// The current it pushed out of each terminal into its node at the last commit, `I − Y v`.
    #[must_use]
    pub fn currents(&self) -> Vec<S> {
        let mut f = vec![S::ZERO; self.terminals.len()];
        self.equivalent.flows(&self.potentials, &mut f);
        f.into_iter().map(|x| S::ZERO - x).collect()
    }
}

impl<S: Scalar + serde::Serialize + serde::de::DeserializeOwned> Element<S> for Norton<S> {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _ctx: &Ctx, v: &[S], flows: &mut [S], jac: &mut [S]) {
        self.equivalent.flows(v, flows);
        for (j, y) in jac.iter_mut().zip(&self.equivalent.admittance) {
            *j = *y;
        }
    }

    // A reduced street has some thirty terminals: its flows without its thousand admittances copied out.
    fn flows(&self, _ctx: &Ctx, v: &[S], flows: &mut [S], _: &mut Vec<S>) {
        self.equivalent.flows(v, flows);
    }

    fn branches(&self) -> &[Branch] {
        if self.pair && !self.sensitive { &PAIR } else { &[] }
    }

    // Its commit reads only its potentials.
    fn steady(&self) -> bool {
        true
    }

    fn sensitive(&self) -> bool {
        self.sensitive
    }

    fn commit(&mut self, _ctx: &Ctx, v: &[S]) {
        self.potentials.clear();
        self.potentials.extend_from_slice(v);
    }
}

#[cfg(test)]
mod tests;
