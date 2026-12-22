//! A pack's power balance over a window: its terminals from the network, the rest from its own books.

use kn_storage::pack::Pack;
use kn_units::{Seconds, Watts};

use super::{Loss, PowerBalance};
use crate::grid::PackReading;

/// A pack's balance over a window, step by step: in, the power the network pushed into its terminals while it
/// charged; out, what its terminals gave while it discharged, each `V I` with the network's own terminal voltage;
/// lost, its cells' heat ([`Loss::Cell`]), its bleed and pre-charge resistors ([`Loss::Copper`]) and the charge lost to
/// side reactions ([`Loss::Side`]); stored, the rate its chemistry's energy rose (`kn_storage::pack::Power::stored`).
/// What is left is the network's terminals against the pack's own and any term its books miss.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PackMeter {
    input: f64,
    output: f64,
    cell: f64,
    copper: f64,
    side: f64,
    stored: f64,
    time: f64,
}

impl PackMeter {
    /// An empty window.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Records one step of `dt` after the pack advanced: its terminals as its link read them from the network.
    pub fn record(&mut self, pack: &Pack, reading: &PackReading, dt: Seconds) {
        let p = pack.power();
        let h = dt.value();
        let terminal = reading.network.value() * reading.current.value();
        let parts = [terminal, p.heat, p.bleed, p.precharge, p.side + p.gas, p.stored()];
        if parts.iter().all(|x| x.is_finite()) {
            if terminal >= 0.0 {
                self.output += terminal * h;
            } else {
                self.input -= terminal * h;
            }
            self.cell += p.heat * h;
            self.copper += (p.bleed + p.precharge) * h;
            self.side += (p.side + p.gas) * h;
            self.stored += p.stored() * h;
        }
        self.time += h;
    }

    /// The window's length.
    #[must_use]
    pub const fn time(&self) -> Seconds {
        Seconds::new(self.time)
    }

    /// The mean balance over the window.
    #[must_use]
    pub fn balance(&self) -> PowerBalance {
        if self.time <= 0.0 {
            return PowerBalance::default();
        }
        let mean = |x: f64| Watts::new(x / self.time);
        let mut b = PowerBalance {
            input: mean(self.input),
            output: mean(self.output),
            stored: mean(self.stored),
            ..Default::default()
        };
        b.set_loss(Loss::Cell, mean(self.cell));
        b.set_loss(Loss::Copper, mean(self.copper));
        b.set_loss(Loss::Side, mean(self.side));
        b
    }
}
