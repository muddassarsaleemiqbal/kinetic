//! What lies on a part's outside (`damage-wear-wear-faults.md` §3.2 item 4): dust, mud, salt and soot by weight, and the
//! sun's fading of its paint.
//!
//! **Water** carries it on and off by one law. Water running over a surface leaves, for each layer, what it carries of it
//! in the depth `h` of water that layer trades with: `dm/dW = c − m / h`, so a layer goes to `c h` by `e^(−W / h)`. Salt
//! trades with the 0.1 mm film that stays on a panel, dust with 2 mm of rain, mud with 20 mm and greasy soot with 50 mm
//! (chosen: a shower cleans the dust off, a wet day the mud, a season the soot; Kimber et al., *IEEE 4th World Conf.
//! Photovoltaic Energy Conversion*, 2006, find 5 to 10 mm of rain to clean solar panels). Clean rain therefore washes,
//! brine off a salted road and the sea's spray salt it, and muddy water cakes it. A pressure washer's jet strips every
//! layer in 1 mm.
//!
//! **Salt rusts.** A surface with over 50 mg/m² of chloride (ISO 8502-9's usual limit before painting) rusts as C4 whenever
//! it is wet, and takes water from the air itself above 75 % humidity, over which common salt melts; under mud, which
//! holds it wet, as C5: the salted mud nobody washed off. Brine freezes at −21 °C and rusts nothing below.
//!
//! **The sun** chalks paint by the ultraviolet it has had: half its gloss gone in a Florida year's 280 MJ/m² (295 to 385 nm),
//! as an old alkyd enamel's (chosen; clear coats last several times as long).

use kn_math::det;
use kn_units::{KilogramsPerSquareMeter, Seconds, WattsPerSquareMeter};

use crate::air::Air;
use crate::class::Class;

/// The depth of water each layer trades with, kg/m²: dust, mud, salt and soot.
const TRADE: [f64; 4] = [2.0, 20.0, 0.1, 50.0];
/// A pressure washer's, for every layer.
const JET: f64 = 1.0;
/// The weight of each layer that hides 63 % of what is under it, kg/m²: dust and soot, fine as they are, and mud.
const HIDES: [f64; 4] = [0.02, 0.5, 0.02, 0.002];
/// The sodium chloride that holds 50 mg/m² of chloride, kg/m².
const SALTED: f64 = 50e-6 * 58.44 / 35.45;
/// The mud that keeps a surface wet, kg/m².
const CAKED: f64 = 0.1;
/// The humidity common salt melts at, and the temperature its brine freezes at, K.
const MELTS: f64 = 0.75;
const BRINE: f64 = 252.0;
/// The ultraviolet that takes half a paint's gloss, J/m².
const HALF: f64 = 280e6;

/// Water that reaches a surface: how much, and what it carries.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Water {
    /// How much of it.
    pub amount: KilogramsPerSquareMeter,
    /// The salt in it, by weight: 0.035 in the sea.
    pub salt: f64,
    /// The soil in it, by weight.
    pub silt: f64,
}

/// What lies on a surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grime {
    /// Dust, mud, salt and soot, kg/m².
    layers: [f64; 4],
    /// The ultraviolet its paint has had, J/m².
    sun: f64,
}

/// How much of a surface each layer hides, and how far its paint has faded, each 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Looks {
    /// Dust.
    pub dust: f64,
    /// Mud.
    pub mud: f64,
    /// White salt.
    pub salt: f64,
    /// Soot.
    pub soot: f64,
    /// The gloss its paint has lost.
    pub faded: f64,
}

impl Grime {
    /// The dust, mud, salt and soot on it.
    #[must_use]
    pub fn layers(&self) -> [KilogramsPerSquareMeter; 4] {
        self.layers.map(KilogramsPerSquareMeter::new)
    }

    /// Dust and soot settle on it.
    pub fn settle(&mut self, dust: KilogramsPerSquareMeter, soot: KilogramsPerSquareMeter) {
        let [on_dust, _, _, on_soot] = &mut self.layers;
        *on_dust += dust.value().max(0.0);
        *on_soot += soot.value().max(0.0);
    }

    /// Dry salt (sodium chloride) settles on it, as the sea's wind brings it.
    pub fn salted(&mut self, salt: KilogramsPerSquareMeter) {
        let [_, _, on, _] = &mut self.layers;
        *on += salt.value().max(0.0);
    }

    /// Mud is thrown on it, and stays.
    pub fn muddied(&mut self, mud: KilogramsPerSquareMeter) {
        let [_, on, _, _] = &mut self.layers;
        *on += mud.value().max(0.0);
    }

    /// `water` runs over it.
    pub fn wet(&mut self, water: &Water) {
        let carries = [0.0, water.silt, water.salt, 0.0];
        for ((layer, depth), carried) in self.layers.iter_mut().zip(TRADE).zip(carries) {
            let rests = carried * depth;
            *layer = rests + (*layer - rests) * det::exp(-water.amount.value().max(0.0) / depth);
        }
    }

    /// A pressure washer's jet lays `water` on it.
    pub fn jet(&mut self, water: KilogramsPerSquareMeter) {
        let left = det::exp(-water.value().max(0.0) / JET);
        self.layers = self.layers.map(|layer| layer * left);
    }

    /// The sun shines on it for `dt` with `ultraviolet` in it (295 to 385 nm).
    pub fn sunned(&mut self, ultraviolet: WattsPerSquareMeter, dt: Seconds) {
        self.sun += (ultraviolet.value() * dt.value()).max(0.0);
    }

    /// It is painted anew: its gloss back, and nothing on it.
    pub fn repaint(&mut self) {
        *self = Self::default();
    }

    /// How it looks.
    #[must_use]
    pub fn looks(&self) -> Looks {
        let mut hidden = [0.0; 4];
        for ((out, layer), hides) in hidden.iter_mut().zip(self.layers).zip(HIDES) {
            *out = 1.0 - det::exp(-layer / hides);
        }
        let [dust, mud, salt, soot] = hidden;
        Looks { dust, mud, salt, soot, faded: 1.0 - det::exp(-core::f64::consts::LN_2 * self.sun / HALF) }
    }

    /// The class it rusts at in `air`, `wet` where water lies on it: the air's own, or worse under salt.
    #[must_use]
    pub fn class(&self, air: &Air, wet: bool) -> Class {
        let [_, mud, salt, _] = self.layers;
        let damp = (wet || air.humidity >= MELTS) && air.temperature.value() > BRINE;
        let salted = match (salt >= SALTED && damp, mud >= CAKED) {
            (false, _) => Class::C1,
            (true, false) => Class::C4,
            (true, true) => Class::C5,
        };
        air.class().max(salted)
    }
}

#[cfg(test)]
mod tests;
