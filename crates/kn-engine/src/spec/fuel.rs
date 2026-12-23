//! The fuel's properties and how it ignites.
//!
//! | fuel | heat, MJ/kg | air, kg/kg | octane | latent, kJ/kg | g/mol | water, kg/kg |
//! | --- | --- | --- | --- | --- | --- | --- |
//! | diesel (EN 590) | 42.6 | 14.5 | (cetane 51) | 250 | 170 | 1.17 |
//! | petrol | 43.0 | 14.6 | as sold | 350 | 110 | 1.21 |
//! | propane (LPG) | 46.4 | 15.67 | 112 | gas | 44.1 | 1.63 |
//! | methane (natural gas) | 50.0 | 17.23 | 120 | gas | 16.0 | 2.25 |
//! | ethanol | 26.9 | 9.00 | 107 | 840 | 46.1 | 1.17 |
//!
//! These are Heywood 2018, Table D.4's, and the water is what their hydrogen burns to; diesel's heat is `validation.md` MECH-05's. What
//! follows from them in an engine built for petrol:
//!
//! - **A gas takes the room of air.** Petrol's vapour is a fiftieth of its charge, methane's nearly a tenth. LPG and natural gas come in
//!   warm and dry, where petrol cools the charge as it evaporates.
//! - **Ethanol cools it more**, and its knock limit lies higher.
//! - **Ethanol will not start in the cold.** It is one substance and not a blend with a light end: the vapour that can stand over it at the
//!   ports' heat is all there is to light. The petrol blended into it starts it.
//!
//! How much of a fuel evaporates before the valve shuts and out of what, and how much longer natural gas burns, are **estimates**
//! (`docs/decisions.md` §1165).

use kn_math::det;

/// How the charge ignites.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Ignition {
    /// Spark ignition, premixed charge, with the fuel's research octane number.
    Spark {
        /// Research octane number.
        ron: f64,
    },
    /// Compression ignition, direct injection, with the fuel's cetane number.
    Compression {
        /// Cetane number.
        cetane: f64,
    },
}

/// Air's molar mass, g/mol, and its heat, J/(kg·K).
const AIR: (f64, f64) = (28.97, 1005.0);
/// The share of a liquid fuel that has evaporated in the ports by the time the valve shuts, and the share of its heat of evaporation
/// that the air gave and not the walls (estimates of a port-injected engine).
const PORTS: (f64, f64) = (0.5, 0.25);
/// Ethanol's vapour pressure, `log₁₀ p(bar) = A − B / (T − C)` (NIST Chemistry WebBook, Ambrose and Sprake 1970, 293 to 367 K, read on
/// down to freezing).
const ANTOINE: [f64; 3] = [5.246_77, 1_598.673, 46.424];
/// The most fuel a cold start is given, over what its air needs (estimate).
const FLOODS: f64 = 4.0;
/// Petrol's and ethanol's densities, kg/m³.
const DENSITIES: [f64; 2] = [745.0, 789.0];

/// A fuel.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fuel {
    /// Lower heating value, J/kg.
    pub lhv: f64,
    /// Stoichiometric air–fuel ratio by mass.
    pub stoich: f64,
    /// Ignition and its fuel quality.
    pub ignition: Ignition,
    /// Its heat of evaporation, J/kg: none for a gas.
    pub latent: f64,
    /// Its vapour's molar mass, g/mol.
    pub molar: f64,
    /// The water a kilogram of it burns to, kg.
    pub water: f64,
    /// How long its flame takes to cross a charge, over petrol's.
    pub slow: f64,
    /// The share of the air it needs that is for ethanol.
    pub alcohol: f64,
}

impl Fuel {
    /// Diesel to EN 590 with a cetane number of 51 (EN 590's minimum).
    #[must_use]
    pub const fn diesel() -> Self {
        Self {
            lhv: 42.6e6,
            stoich: 14.5,
            ignition: Ignition::Compression { cetane: 51.0 },
            latent: 250e3,
            molar: 170.0,
            water: 1.17,
            slow: 1.0,
            alcohol: 0.0,
        }
    }

    /// Petrol of research octane `ron`.
    #[must_use]
    pub const fn petrol(ron: f64) -> Self {
        Self {
            lhv: 43.0e6,
            stoich: 14.6,
            ignition: Ignition::Spark { ron },
            latent: 350e3,
            molar: 110.0,
            water: 1.21,
            slow: 1.0,
            alcohol: 0.0,
        }
    }

    /// LPG, as propane, let in as a gas.
    #[must_use]
    pub const fn propane() -> Self {
        Self {
            lhv: 46.4e6,
            stoich: 15.67,
            ignition: Ignition::Spark { ron: 112.0 },
            latent: 0.0,
            molar: 44.1,
            water: 1.63,
            ..Self::petrol(112.0)
        }
    }

    /// Natural gas, as methane. Its flame is the slowest: a tenth longer over the charge (estimate).
    #[must_use]
    pub const fn methane() -> Self {
        Self {
            lhv: 50.0e6,
            stoich: 17.23,
            ignition: Ignition::Spark { ron: 120.0 },
            latent: 0.0,
            molar: 16.04,
            water: 2.25,
            slow: 1.1,
            ..Self::petrol(120.0)
        }
    }

    /// Ethanol in petrol of research octane `ron`, the `share` of the litres that is ethanol: 0.1 is E10, 0.85 E85 and 1 neat.
    #[must_use]
    pub fn ethanol(share: f64, ron: f64) -> Self {
        let share = share.clamp(0.0, 1.0);
        let [light, heavy] = DENSITIES;
        let mass = share * heavy / (share * heavy + (1.0 - share) * light);
        let petrol = Self::petrol(ron);
        let mix = |a: f64, b: f64| a + (b - a) * mass;
        let stoich = mix(petrol.stoich, 9.0);
        // By their molecules, of which ethanol has most: a tenth of the litres does nearly a quarter of what all would.
        let molecules = |m: f64, g: f64| m / g;
        let (e, p) = (molecules(mass, 46.07), molecules(1.0 - mass, petrol.molar));
        Self {
            lhv: mix(petrol.lhv, 26.9e6),
            stoich,
            ignition: Ignition::Spark { ron: ron + (107.0 - ron) * e / (e + p) },
            latent: mix(petrol.latent, 840e3),
            molar: 1.0 / (e + p),
            water: mix(petrol.water, 1.17),
            slow: 1.0,
            alcohol: mass * 9.0 / stoich,
        }
    }

    /// True for compression ignition.
    #[must_use]
    pub const fn is_diesel(&self) -> bool {
        matches!(self.ignition, Ignition::Compression { .. })
    }

    /// Whether it comes into the ports as a gas.
    #[must_use]
    pub const fn is_gas(&self) -> bool {
        self.latent <= 0.0
    }

    /// The room its vapour takes in the ports for each part of air, at `lambda`.
    fn room(&self, lambda: f64) -> f64 {
        let gone = if self.is_gas() { 1.0 } else { PORTS.0 };
        gone * AIR.0 / (self.molar * self.stoich * lambda.max(0.3))
    }

    /// The share of a petrol charge's air that a charge of it has at `lambda`, by the room its vapour takes.
    #[must_use]
    pub fn leaves(&self, lambda: f64) -> f64 {
        if self.is_diesel() {
            return 1.0;
        }
        (1.0 + Self::petrol(95.0).room(lambda)) / (1.0 + self.room(lambda))
    }

    /// How much colder than petrol leaves it the charge is at `lambda` once it has evaporated, K: less than none for a gas.
    #[must_use]
    pub fn cools(&self, lambda: f64) -> f64 {
        if self.is_diesel() {
            return 0.0;
        }
        let takes = |f: &Self| PORTS.1 * f.latent / (f.stoich * lambda.max(0.3) * AIR.1);
        takes(self) - takes(&Self::petrol(95.0))
    }

    /// How many times what the air needs a controller gives in a cold start to have enough of it stand as vapour: past [`FLOODS`] it would
    /// wet the plugs.
    #[must_use]
    pub fn feeds(&self, at: (f64, f64)) -> f64 {
        let holds = self.evaporates(at, 1.0) - (1.0 - self.alcohol);
        if holds >= self.alcohol { 1.0 } else { ((1.0 - holds) / (1.0 - self.alcohol).max(1e-9)).min(FLOODS) }
    }

    /// The most of the air's need for fuel that can stand as vapour in ports at `t`, K, and `p`, Pa, with `phi` of it let in, 1 for all it
    /// needs: all of a gas and of petrol, whose light end sees to it, and of ethanol what its vapour pressure holds.
    #[must_use]
    pub fn evaporates(&self, (p, t): (f64, f64), phi: f64) -> f64 {
        if self.alcohol <= 0.0 {
            return phi;
        }
        let [a, b, c] = ANTOINE;
        let stands = 1e5 * det::exp(core::f64::consts::LN_10 * (a - b / (t - c).max(20.0)));
        let holds = if stands < p { stands / (p - stands) * 46.07 / AIR.0 * 9.0 } else { f64::INFINITY };
        phi * (1.0 - self.alcohol) + (phi * self.alcohol).min(holds)
    }
}
