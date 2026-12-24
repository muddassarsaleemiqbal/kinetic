//! Thermal runaway: a lithium-ion cell's exothermic decompositions, each first order with an Arrhenius rate (Hatchard,
//! MacNeil, Basu & Dahn, "Thermal model of cylindrical and prismatic lithium-ion cells", *J. Electrochem. Soc.*
//! 148(7), 2001; the abuse-reaction set as Kim, Pesaran & Spotnitz, *J. Power Sources* 170, 2007, tabulate it).
//!
//! Three reactions: the solid-electrolyte interphase's breakdown, the lithiated anode with the electrolyte, and the
//! charged cathode with the electrolyte. Each holds a reactant fraction `c` that falls as `dc/dt = −A e^(−E/RT) c`
//! and releases its heat as it goes. Over a step the fraction falls exactly at the step's starting temperature,
//! `c ← c e^(−k Δt)`, so however fast a reaction runs it releases no more than it holds: the step stays bounded at
//! 240 Hz through the runaway itself.
//!
//! Two simplifications of Hatchard's model (`docs/decisions.md` §186): the anode reaction drops its tunnelling factor
//! `exp(−z/z_0)` (its SEI thickness term), and the cathode's `α (1 − α)` is taken as first order. Both make the
//! onset somewhat earlier; the trigger temperature is the balance of this heat against the cell's cooling.
//!
//! **The charge is the fuel.** What the electrodes react is the lithium the cell's charge is made of: measured, a cell's heat
//! grows in a line with how charged it is and comes to about the energy it stored (Lamb and others, Sandia, OSTI 1810705
//! and 1763627). So the electrodes' heat is in proportion to the charge still in them, and reacting they use it up: a cell a nail has
//! drained burns the less for it, and a burnt cell holds no charge (`docs/decisions.md` §779).

use crate::cell::Chemistry;

/// One decomposition: its frequency factor (1/s), `E_a / R_u` (K) and heat per amp-hour of the cell (J/Ah).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reaction {
    /// The frequency factor `A`, 1/s.
    pub frequency: f64,
    /// `E_a / R_u`, K.
    pub activation: f64,
    /// Its whole heat per amp-hour of the cell, J/Ah.
    pub heat: f64,
}

/// The heat of an amp-hour's SEI and lithiated anode, J, for each gram of its graphite: 257 J/g on 0.15 of it and 1,714 on 0.75.
const SEI: f64 = 0.15 * 257.0;
/// See [`SEI`].
const ANODE: f64 = 0.75 * 1714.0;

/// The three with `graphite` grams of it an amp-hour, and `cathode` J an amp-hour from the cathode. Their rates are Hatchard's
/// as Kim et al. tabulate them: SEI 1.667e15 /s and 1.3508e5 J/mol, anode 2.5e13 /s and the same, cathode (LiCoO₂)
/// 6.667e13 /s and 1.396e5 J/mol (read where Bugryniec and Brown print them, IET, 2023, White Rose eprint 206167).
const fn three(graphite: f64, cathode: f64) -> [Reaction; 3] {
    [
        Reaction { frequency: 1.667e15, activation: 16_247.0, heat: SEI * graphite },
        Reaction { frequency: 2.5e13, activation: 16_247.0, heat: ANODE * graphite },
        Reaction { frequency: 6.667e13, activation: 16_791.0, heat: cathode },
    ]
}

/// NMC: 3.26 g of graphite an amp-hour (10.92 g in Golubkov and others' 3.35 Ah cell, *RSC Advances* 5, 2015, table 1), and 24.9 kJ in all from
/// a 2.2 Ah cell (Lei and others, *Batteries* 3(2):14, 2017).
static NMC: [Reaction; 3] = three(3.26, 24_900.0 / 2.2 - 3.26 * (SEI + ANODE));
/// LFP: 4.40 g an amp-hour (4.84 g in 1.1 Ah) and 7.3 kJ from 1.1 Ah, from the same two. Its cathode hardly reacts.
static LFP: [Reaction; 3] = three(4.40, 7_300.0 / 1.1 - 4.40 * (SEI + ANODE));
/// LTO: no graphite, and no measured total found. Its cathode is NMC's, which leaves it 0.62 of NMC's heat, 7.0 kJ an amp-hour, for 0.62 of its
/// voltage. A 1.28 Ah titanate cell of 38.6 g, heated slowly till it failed at 150 °C, went on to 419 °C (Tang and others, *Applied Thermal
/// Engineering* 179, 2020, 115665): 7.3 to 8.9 kJ an amp-hour at 0.9 to 1.1 J/(g K), what it lost on the way left out.
static LTO: [Reaction; 3] = three(0.0, 24_900.0 / 2.2 - 3.26 * (SEI + ANODE));
/// Lead-acid has none of them.
static NONE: [Reaction; 3] = three(0.0, 0.0);

/// The reactions of a cell of `chemistry`, charged full.
#[must_use]
pub const fn reactions(chemistry: Chemistry) -> &'static [Reaction; 3] {
    match chemistry {
        Chemistry::Nmc => &NMC,
        Chemistry::Lfp => &LFP,
        Chemistry::Lto => &LTO,
        Chemistry::LeadAcid => &NONE,
    }
}

/// What a cell's reactions have left.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reactants {
    /// The reactant left in each, 1 new and 0 spent.
    left: [f64; 3],
    /// The charge its electrodes have reacted away, a share of its capacity.
    #[serde(default)]
    burnt: f64,
}

impl Default for Reactants {
    fn default() -> Self {
        Self { left: [1.0; 3], burnt: 0.0 }
    }
}

impl Reactants {
    /// What is left of its electrodes, by their heat.
    fn electrodes(&self, reactions: &[Reaction; 3]) -> f64 {
        let whole: f64 = reactions.iter().skip(1).map(|r| r.heat).sum();
        let left: f64 = self.left.iter().zip(reactions).skip(1).map(|(c, r)| c * r.heat).sum();
        if whole > 0.0 { left / whole } else { 0.0 }
    }

    /// Advances them over `dt` seconds at temperature `t` (K) in a cell of `amp_hours` at state of `charge`, `front` of what is left
    /// taken by a fire going through it (`pack::Spot`); returns the heat released, W, and the share of its charge the electrodes have not reacted away.
    pub fn advance(
        &mut self,
        reactions: &[Reaction; 3],
        (amp_hours, charge): (f64, f64),
        (t, front): (f64, f64),
        dt: f64,
    ) -> (f64, f64) {
        let had = self.electrodes(reactions);
        let lithium = if had > 0.0 { kn_math::det::clamp(charge / had, 0.0, 1.0) } else { 0.0 };
        let mut energy = 0.0;
        // The first two share an activation, and so its exponential.
        let mut last = (f64::NAN, 0.0);
        for ((c, r), fuel) in self.left.iter_mut().zip(reactions).zip([1.0, lithium, lithium]) {
            if r.activation != last.0 {
                last = (r.activation, kn_math::det::exp(-r.activation / t));
            }
            let k = r.frequency * last.1;
            let left = *c * kn_math::det::exp(-k * dt) * (1.0 - front);
            energy += (*c - left) * r.heat * amp_hours * fuel;
            *c = left;
        }
        let kept = if had > 0.0 { self.electrodes(reactions) / had } else { 1.0 };
        self.burnt += (1.0 - kept) * kn_math::det::max(charge, 0.0);
        (energy / dt, kept)
    }

    /// The charge its electrodes have reacted away, a share of its capacity.
    #[must_use]
    pub const fn burnt(&self) -> f64 {
        self.burnt
    }

    /// The share of its reactions' heat it has released.
    #[must_use]
    pub fn spent(&self, reactions: &[Reaction; 3]) -> f64 {
        let total: f64 = reactions.iter().map(|r| r.heat).sum();
        let left: f64 = self.left.iter().zip(reactions).map(|(c, r)| c * r.heat).sum();
        1.0 - left / total
    }
}
