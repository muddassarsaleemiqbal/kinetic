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

/// The three reactions of a graphite cell, as Kim et al. (2007, Table 1) give Hatchard's constants, as recalled
/// and not checked against the paper's text: SEI `A` = 1.667e15 /s, `E_a` = 1.3508e5 J/mol, 257 J/g of carbon, its
/// fraction 0.15; anode 2.5e13 /s, 1.3508e5 J/mol, 1714 J/g of carbon, fraction 0.75; cathode (LiCoO₂) 6.667e13 /s,
/// 1.396e5 J/mol, 314 J/g of cathode. Per amp-hour, 2.4 g of carbon and 4.8 g of cathode (an estimate from an
/// 18650's make-up).
pub const GRAPHITE: [Reaction; 3] = [
    Reaction { frequency: 1.667e15, activation: 16_247.0, heat: 0.15 * 257.0 * 2.4 },
    Reaction { frequency: 2.5e13, activation: 16_247.0, heat: 0.75 * 1714.0 * 2.4 },
    Reaction { frequency: 6.667e13, activation: 16_791.0, heat: 314.0 * 4.8 },
];

/// The reactant left in each of a cell's reactions, 1 new and 0 spent.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reactants(pub [f64; 3]);

impl Default for Reactants {
    fn default() -> Self {
        Self([1.0; 3])
    }
}

impl Reactants {
    /// Advances them over `dt` seconds at temperature `t` (K) in a cell of `amp_hours`; returns the heat released, W.
    pub fn advance(&mut self, reactions: &[Reaction; 3], amp_hours: f64, t: f64, dt: f64) -> f64 {
        let mut energy = 0.0;
        for (c, r) in self.0.iter_mut().zip(reactions) {
            let k = r.frequency * kn_math::det::exp(-r.activation / t);
            let left = *c * kn_math::det::exp(-k * dt);
            energy += (*c - left) * r.heat * amp_hours;
            *c = left;
        }
        energy / dt
    }

    /// The share of its reactions' heat it has released.
    #[must_use]
    pub fn spent(&self, reactions: &[Reaction; 3]) -> f64 {
        let total: f64 = reactions.iter().map(|r| r.heat).sum();
        let left: f64 = self.0.iter().zip(reactions).map(|(c, r)| c * r.heat).sum();
        1.0 - left / total
    }
}
