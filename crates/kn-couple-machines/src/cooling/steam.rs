//! The gas in a cooling circuit: the header's air, the steam of coolant hotter than it can be, and what the cap lets out.
//!
//! **Boiling point.** Glycol does not boil off with the water, so half-and-half coolant has only its water's part of
//! water's vapour pressure (Raoult's law): 76 molecules of every hundred, which boil at 108 °C at the atmosphere's pressure
//! and at 130 °C under a 1.1 bar cap. Water's own is Antoine's, `log₁₀ p = 8.14019 − 1810.94 / (t + 244.485)` in mmHg and °C
//! (99 to 374 °C; *Lange's Handbook of Chemistry*).
//!
//! **Flash.** Over a step the coolant is taken at one temperature with its steam at one pressure, the header's. If it stands
//! above the boiling point there, so much boils that what that costs brings it down to the boiling point of the pressure
//! the new steam makes; if below, steam goes back into it the same way. The two meet at one amount, found by halving.

use kn_math::det;

/// Water's heat of vaporisation at about 120 °C, J/kg (Çengel and Boles, *Thermodynamics*, 8th ed., table A-4).
pub(super) const LATENT: f64 = 2.20e6;
/// Water's part of the molecules of a coolant half glycol by volume.
const WATER: f64 = 0.756;
/// Steam's gas constant, J/(kg·K).
const STEAM: f64 = 461.5;
/// Burned gas's, J/(kg·K).
const GAS: f64 = 287.0;
/// A standard atmosphere, Pa.
const ATMOSPHERE: f64 = 101_325.0;
/// How far under the atmosphere the cap's little valve lets air back in, Pa.
const VACUUM: f64 = 0.1e5;
/// A sharp hole's discharge coefficient, and coolant's density.
const HOLE: (f64, f64) = (0.61, 1040.0);
/// The coolant that gas on its way out of a full header carries with it, by volume at one atmosphere (estimate).
const FROTH: f64 = 0.03;
/// Halvings in the search for how much boils.
const HALVINGS: u32 = 48;

/// The boiling point at `p` Pa absolute, K.
pub(super) fn boiling(p: f64) -> f64 {
    let mmhg = p.max(1.0) / WATER / 133.322;
    1810.94 / (8.140_19 - det::log10(mmhg)) - 244.485 + 273.15
}

/// The gases in a circuit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Gases {
    /// The air and burned gas, as the volume they fill at one atmosphere, m³.
    pub air: f64,
    /// The steam, kg.
    pub steam: f64,
    /// The coolant's temperature the steam is at, K.
    warm: f64,
}

/// What a cap let out in a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Out {
    /// Coolant, m³.
    pub liquid: f64,
    /// Steam, kg.
    pub steam: f64,
}

impl Gases {
    /// Air filling `volume` m³ at one atmosphere, no steam.
    pub fn air(volume: f64) -> Self {
        Self { air: volume.max(0.0), steam: 0.0, warm: 373.15 }
    }

    /// `kg` of steam at `t` K as the volume it fills at one atmosphere.
    fn volume(kg: f64, t: f64) -> f64 {
        kg * STEAM * t / ATMOSPHERE
    }

    /// All of it as the volume it fills at one atmosphere, m³.
    pub fn content(&self) -> f64 {
        self.air + Self::volume(self.steam, self.warm)
    }

    /// Its pressure in `space` m³, Pa absolute.
    fn pressure(&self, space: f64) -> f64 {
        ATMOSPHERE * self.content() / space.max(1e-9)
    }

    /// `kg` of burned gas comes in at `t` K.
    pub fn blown(&mut self, kg: f64, t: f64) {
        self.air += kg.max(0.0) * GAS * t / ATMOSPHERE;
    }

    /// Boils coolant at `t` K that holds `heat` J/K, with `space` m³ over it, or takes its steam back; gives the steam
    /// made, kg (negative: taken back).
    pub fn flash(&mut self, space: f64, t: f64, heat: f64) -> f64 {
        self.warm = t;
        let had = self.steam;
        // The heat left over the boiling point once the steam is `kg`: less, the more there is.
        let over = |kg: f64| {
            let p = ATMOSPHERE * (self.air + Self::volume(kg, t)) / space.max(1e-9);
            heat * (t - boiling(p)) - LATENT * (kg - had)
        };
        if over(0.0) <= 0.0 {
            self.steam = 0.0;
            return -had;
        }
        let (mut low, mut high) = (0.0, had + (heat * (t - boiling(1e4))).max(0.0) / LATENT + 1e-9);
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if over(middle) > 0.0 { low = middle } else { high = middle }
        }
        self.steam = low;
        low - had
    }

    /// Where it stands over `cap`'s pressure (gauge) in `space` m³, the cap's hole lets it out over `dt` with the coolant at
    /// `t`: the air while more than `film` m³ of it is left at the top, then the coolant under it, and steam once there is
    /// more than `neck` m³ of that. Air carries coolant with it as froth, more the fuller the circuit stands (`wet`, 0 to
    /// 1). Where it stands under the atmosphere, air comes in.
    pub fn vent(
        &mut self,
        space: f64,
        cap: (f64, f64),
        (film, neck, wet): (f64, f64, f64),
        (t, dt): (f64, f64),
    ) -> Out {
        let p = self.pressure(space);
        let (over, area) = (p - ATMOSPHERE - cap.0, cap.1);
        let mut out = Out::default();
        if p < ATMOSPHERE - VACUUM {
            self.air += (ATMOSPHERE - VACUUM - p) * space / ATMOSPHERE;
        } else if over > 0.0 {
            let share = ATMOSPHERE / p;
            // As much gas as brings it down to the cap's pressure, at the rate the hole passes it.
            let spare = over * space / ATMOSPHERE;
            let gas = |density: f64| HOLE.0 * area * det::sqrt(2.0 * over / density) * dt / share;
            if self.air * share > film {
                let gone = spare.min(gas(p / (GAS * 330.0))).min(self.air);
                self.air -= gone;
                out.liquid = FROTH * wet * gone;
            } else if Self::volume(self.steam, t) * share > neck {
                let kg = spare.min(gas(p / (STEAM * t))) * ATMOSPHERE / (STEAM * t);
                out.steam = kg.min(self.steam);
                self.steam -= out.steam;
            } else {
                out.liquid = HOLE.0 * area * det::sqrt(2.0 * over / HOLE.1) * dt;
            }
        }
        out
    }

    /// Air comes in through a hole and bubbles up until it stands in `space` m³ at the atmosphere's pressure, if it stood
    /// under it.
    pub fn breathe(&mut self, space: f64) {
        self.air += (space - self.content()).max(0.0);
    }

    /// What of `space` m³ lies outside a header of `room` m³: the steam, which is where the heat is, and what air the header
    /// cannot hold.
    pub fn outside(&self, space: f64, room: f64) -> f64 {
        let steam = space * Self::volume(self.steam, self.warm) / self.content().max(1e-12);
        steam + (space - steam - room).max(0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::{ATMOSPHERE, Gases, LATENT, boiling};

    /// Half glycol boils at about 107 to 108 °C at sea level and near 130 °C under 1.1 bar (ASHRAE *Handbook:
    /// Fundamentals*, ch. 31, and coolant makers' charts at 15 lbf/in²: 129 °C).
    #[test]
    fn half_glycol_boils_where_the_charts_have_it() {
        assert!((boiling(ATMOSPHERE) - 273.15 - 108.0).abs() < 1.0, "{}", boiling(ATMOSPHERE) - 273.15);
        assert!((boiling(ATMOSPHERE + 1.1e5) - 273.15 - 130.5).abs() < 1.0, "{}", boiling(ATMOSPHERE + 1.1e5) - 273.15);
    }

    /// Ten litres of coolant five kelvin over boiling, a litre and a half of air over them: steam is made until its
    /// pressure and what it costs meet, and cooled again, all of it goes back.
    #[test]
    fn a_flash_ends_at_the_boiling_point_of_its_own_pressure() {
        let (space, heat, t) = (1.5e-3, 10.0 * 1.04 * 3550.0, boiling(ATMOSPHERE) + 5.0);
        let mut g = Gases::air(space);
        let made = g.flash(space, t, heat);
        let left = t - made * LATENT / heat;
        assert!(made > 1e-5 && (left - boiling(g.pressure(space))).abs() < 1e-6, "{made} {left}");
        // Where it ended it stays, but for the steam's own cooling.
        assert!(g.flash(space, left, heat).abs() < 0.03 * made);
        assert!(g.flash(space, 360.0, heat) < -0.9 * made && g.steam <= 0.0);
    }
}
