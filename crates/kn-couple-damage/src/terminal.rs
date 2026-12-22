//! A battery's cable ends and a frame's earth straps gone bad (`damage-wear-wear-faults.md` §2.9 item 4, §3.2): a lug that the
//! weather has eaten under, or whose bolt was never tight, is a resistance in the circuit it carries. A lamp hardly minds; a
//! starter's hundreds of amperes lose their volts in it, the engine turns slowly or only clicks, and the lug runs hot.
//!
//! **Tight.** Two metals pressed together touch at spots whose area is the load over the softer one's hardness, and the
//! current that crowds through them meets `R = ½ (ρ₁ + ρ₂)/2 · √(π H / F)` (Holm, *Electric Contacts*, 4th ed. 1967, §8):
//! copper on steel under an M8's 5 kN, some 40 µΩ. A quarter of the clamp, twice the resistance.
//!
//! **Corroded.** Rust creeping in under the lug takes the spots one by one. The metal lost there leaves `e^(−d / d₀)` of them,
//! `d₀` = 17 µm: an estimate, set so that an earth strap's bare steel after three years of salted roads (ISO 9223's C4, 115 µm)
//! is at 45 mΩ, about the least of the 50 to 500 the design gives a bad one. No worse than half an ohm, where
//! the damp rust itself still carries.

use kn_corrosion::{Class, Finish, Metal, Segment, Surface};
use kn_math::det;
use kn_net_core::{Handle, Network};
use kn_net_dc::Resistor;
use kn_units::{Meters, Ohms, Seconds, Watts};

/// The loss that takes all but `1/e` of the metal that touches, m, and the most a bad one comes to, Ω.
const EATEN: f64 = 17e-6;
const WORST: f64 = 0.5;

/// A copper lug on clean steel under an M8 bolt done up.
pub const CLEAN: Ohms = Ohms::new(5e-5);

/// A bolted cable end.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Terminal {
    /// What of it stands in the network.
    pub resistor: Handle<Resistor>,
    /// Its resistance clean and tight.
    pub clean: Ohms,
    /// How tight it is, over what it should be: 1 done up, 0.01 left finger-tight.
    pub clamp: f64,
    /// The steel under the lug.
    pub steel: Surface,
}

impl Terminal {
    /// A battery's or an engine's, clean and tight ([`CLEAN`]), on bare steel, as `resistor`.
    #[must_use]
    pub const fn new(resistor: Handle<Resistor>) -> Self {
        Self { resistor, clean: CLEAN, clamp: 1.0, steel: Surface::new(Metal::CarbonSteel, Finish::Bare) }
    }

    /// Its resistance now.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        let tight = self.clean.value() / det::sqrt(self.clamp.clamp(1e-6, 1.0));
        Ohms::new(det::min(tight * det::exp(self.steel.loss().value() / EATEN), WORST))
    }

    /// Weathers it for `elapsed` through `segments` of the year ([`Surface::advance_calendar`]).
    pub fn weather(&mut self, elapsed: Seconds, segments: &[Segment]) {
        self.steel.advance_calendar(elapsed, segments);
    }

    /// Weathers it by one live step in air of `class`.
    pub fn tick(&mut self, step: Seconds, class: Class) {
        self.steel.tick(step, class);
    }

    /// Undone, scraped bright and done up again.
    pub fn clean(&mut self) {
        (self.steel, self.clamp) = (Surface::new(Metal::CarbonSteel, Finish::Bare), 1.0);
    }

    /// The loss under the lug.
    #[must_use]
    pub fn eaten(&self) -> Meters {
        self.steel.loss()
    }

    /// Puts its resistance in the network, before its step.
    pub fn apply(&self, net: &mut Network<f64>) {
        if let Some(r) = net.get_mut(self.resistor) {
            r.set_resistance(self.resistance());
        }
    }

    /// The heat it makes: what a hand on the lug feels.
    #[must_use]
    pub fn heat(&self, net: &Network<f64>) -> Watts {
        let amps = net.get(self.resistor).map_or(0.0, |r| r.current().value());
        Watts::new(amps * amps * self.resistance().value())
    }
}
