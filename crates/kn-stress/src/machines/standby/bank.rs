//! The bank's contactors (`docs/decisions.md` §1032): each step that goes in beside others is filled by them through the bars' microhenries, some thousands of amperes for a tenth of a millisecond, and tips
//! that this blows apart as they touch weld. A capacitor contactor puts a coil of resistance wire in first, and its tips see nothing of it.

use core::f64::consts::SQRT_2;

use kn_net::Network;
use kn_net::ac::{Contactor, Inrush, Tips, left};
use kn_units::{Amps, Farads, Henries, Ohms, Seconds, Volts};

use kn_math::Complex;

use super::super::specs::OMEGA_50;
use super::wiring::{Board, PHASE, STEPS};

/// A step's lead to the bars and the mains' transformer's inductance, H.
const LEADS: (f64, f64) = (0.8e-6, 6e-5);
/// The loop's own resistance, and what the resistance wire adds, Ω.
const LOOP: f64 = 2e-3;
const WIRE: f64 = 1.5;
/// The time that a step's resistors take to bring it to 75 V, s: shortened with the regulator's own rest.
const DRAINS: Seconds = Seconds::new(20.0);
/// What a contactor is rated at over its step's own current.
const RATED: f64 = 1.6;

/// One step's contactor.
#[derive(Clone, Copy, Debug)]
struct Step {
    welded: bool,
    /// How long it has been out, s.
    out: f64,
}

/// The bank's contactors.
#[derive(Clone, Debug)]
pub(super) struct Bank {
    steps: [Step; 4],
    /// Whether they are capacitor contactors, with resistance wire that goes in first.
    pub(super) wired: bool,
    /// Whether somebody has it switched to hand, all of it in.
    pub(super) by_hand: bool,
    /// The last inrush and what would have welded those tips, A.
    pub(super) rushed: (f64, f64),
}

impl Bank {
    pub(super) const fn new() -> Self {
        let steps = [Step { welded: false, out: 1e6 }; 4];
        Self { steps, wired: true, by_hand: false, rushed: (0.0, 0.0) }
    }

    /// How many of its contactors have welded shut.
    pub(super) fn welded(&self) -> usize {
        self.steps.iter().filter(|s| s.welded).count()
    }

    /// New contactors.
    pub(super) const fn mend(&mut self) {
        *self = Self { wired: self.wired, by_hand: self.by_hand, ..Self::new() };
    }

    /// Closes and opens the steps as the regulator, or the hand, `asks`, with the board at `volts`, a share of rated; says what is in, var at rated voltage.
    pub(super) fn switch(
        &mut self,
        net: &mut Network<Complex>,
        board: &Board,
        (asks, volts): (impl Iterator<Item = bool>, f64),
        dt: Seconds,
    ) -> f64 {
        let farads = |q: f64| q / (3.0 * OMEGA_50 * PHASE * PHASE);
        let shut = |net: &Network<Complex>, k| net.get(k).is_some_and(Contactor::closed);
        let mut beside: f64 = board.bank.iter().zip(STEPS).filter(|((k, _), _)| shut(net, *k)).map(|(_, q)| q).sum();
        for (((step, (k, _)), q), on) in self.steps.iter_mut().zip(&board.bank).zip(STEPS).zip(asks) {
            let was = shut(net, *k);
            let on = on || self.by_hand || step.welded;
            if on && !was && volts > 0.5 {
                let crest = SQRT_2 * PHASE;
                let holds = left(Volts::new(crest), DRAINS, Seconds::new(step.out));
                let (lead, feed) = LEADS;
                let ohms = Ohms::new(LOOP + if self.wired { WIRE } else { 0.0 });
                let leads = (Henries::new(lead), Henries::new(feed));
                let rush = Inrush::beside(Farads::new(farads(q)), Farads::new(farads(beside)), leads, ohms);
                let peak = rush.peak(Volts::new(crest * (volts + holds))).value();
                let tips = Tips::of(Amps::new(RATED * q / (3.0 * PHASE))).welds().value();
                step.welded = peak > tips;
                self.rushed = (peak, tips);
                beside += q;
            }
            if let Some(k) = net.get_mut(*k) {
                if on { k.close() } else { k.open() }
            }
            step.out = if on { 0.0 } else { step.out + dt.value() };
        }
        beside
    }
}
