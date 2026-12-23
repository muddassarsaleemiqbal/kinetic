//! The air a person breathes, and what bad air does to them (`person-physiology-camera.md` §1.3).
//!
//! Four things go wrong with the air in a shut room or a cab, and all four are measured in the published tables.
//!
//! **Too little oxygen.** Air is 20.9 % oxygen. Under 19.5 % it counts as oxygen-deficient, the figure at which American
//! regulation makes a confined space dangerous (29 CFR 1910.146). Between 16 and 19 % the breathing quickens and judgement
//! begins to go; between 12 and 16 % judgement is poor and the lips go blue; by 10 % a person faints; under 6 % they are
//! unconscious in a minute or two (NIOSH's and the gas detector makers' own tables, which agree).
//!
//! **Too much carbon dioxide.** At 1 % a person is drowsy; at 3 % the breathing doubles and the head aches; 4 % is NIOSH's
//! immediately-dangerous mark; at 5 % the breathing is four times over and there is dizziness within half an hour; between
//! 7 and 10 % a person goes unconscious in minutes. Flooding a shut room with a fire's carbon dioxide does both at once: it
//! puts the oxygen down and the carbon dioxide up, which is the case [`crate::breath`] was written for, after the design's
//! own example of a suppression system let off in a sealed genset container.
//!
//! **Carbon monoxide.** It takes the blood's haemoglobin over 200 times more readily than oxygen does, and what counts is
//! how much of the haemoglobin it has taken. Stewart's equation for that (R. D. Stewart et al., *Journal of the American
//! Medical Association* 229, 1974, as the fire engineers' handbooks give it) is
//! `COHb % = 3.317e-5 · C^1.036 · V · t` with the concentration C in ppm, the breathing V in litres a minute and the time t
//! in minutes. The harm goes by the share taken: a headache begins around a tenth of it, a throbbing headache and sickness
//! by a fifth, confusion by three tenths, collapse by two fifths, and over half is a coma.
//!
//! **Smoke.** How far a person can see in it is `K / σ`, with σ the smoke's extinction coefficient per metre and K about 3
//! for something that only reflects light, 8 for a lit sign (T. Jin, *Journal of Fire and Flammability* 9, 1978).
//!
//! How hard the person breathes follows from their own work: a litre of oxygen burned gives about 20.9 kJ, and the lungs
//! move some 25 litres of air for each litre of oxygen taken. At rest, 100 W of metabolism, that is 7 litres a minute,
//! which is what a resting adult moves.

use kn_math::det;
use kn_units::{Meters, Seconds, Watts};

/// Fresh air's oxygen, by volume.
pub const FRESH_OXYGEN: f64 = 0.2095;
/// Where the air counts as oxygen-deficient, where judgement goes, where a person faints and where they go out, by volume.
pub const THIN: f64 = 0.195;
const MUDDLES: f64 = 0.16;
const FAINTS: f64 = 0.12;
const OUT: f64 = 0.10;
/// The carbon dioxide at which breathing doubles and the head aches, at which there is dizziness within the half hour, and
/// at which a person goes out in minutes, by volume.
const HEADACHE: f64 = 0.03;
const DIZZY: f64 = 0.05;
const SMOTHERS: f64 = 0.075;
/// Stewart's constant and power for the haemoglobin carbon monoxide takes, with ppm, litres a minute and minutes.
const STEWART: f64 = 3.317e-5;
const POWER: f64 = 1.036;
/// The share of the haemoglobin taken at which the head aches, at which a person is confused, at which they collapse, and
/// at which they are in a coma, %.
const ACHES: f64 = 10.0;
const CONFUSED: f64 = 30.0;
const COLLAPSES: f64 = 40.0;
const COMA: f64 = 50.0;
/// The half-life of carbon monoxide in the blood in fresh air, s: about 5 hours (the same handbooks).
const HALF: f64 = 5.0 * 3_600.0;
/// The heat a litre of oxygen gives when it is burned, J, and the air the lungs move for each litre of it.
const OXYGEN: f64 = 20.9e3;
const PER_LITRE: f64 = 25.0;
/// Jin's constant for seeing something that reflects light in smoke.
pub const REFLECTS: f64 = 3.0;

/// The air at a person's head.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breathed {
    /// Its oxygen, by volume.
    pub oxygen: f64,
    /// Its carbon dioxide, by volume.
    pub carbon_dioxide: f64,
    /// Its carbon monoxide, ppm.
    pub monoxide: f64,
    /// Its smoke's extinction coefficient, 1/m.
    pub soot: f64,
}

impl Breathed {
    /// Fresh outdoor air.
    pub const FRESH: Self = Self { oxygen: FRESH_OXYGEN, carbon_dioxide: 0.0004, monoxide: 0.0, soot: 0.0 };
}

/// What the air is doing to a person now.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breath {
    /// The share of their haemoglobin that carbon monoxide has taken, %.
    pub taken: f64,
    /// How much harder they are breathing than in fresh air.
    pub harder: f64,
    /// The air is thin or foul enough to warn them to get out.
    pub warned: bool,
    /// Their judgement is going.
    pub muddled: bool,
    /// They are about to collapse.
    pub faint: bool,
    /// They are unconscious.
    pub out: bool,
    /// How far they can see through the smoke.
    pub sees: Meters,
}

/// A person breathing the air they are in.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breathing {
    /// The share of the haemoglobin carbon monoxide has taken, %.
    taken: f64,
    /// The air as it was last breathed.
    air: Option<Breathed>,
    /// How long they have breathed air that would put them out, s.
    under: f64,
}

impl Breathing {
    /// A person who has been breathing fresh air.
    #[must_use]
    pub fn fresh() -> Self {
        Self::default()
    }

    /// A step of `dt` breathing `air` while their metabolism runs at `work`.
    pub fn step(&mut self, air: Breathed, work: Watts, dt: Seconds) {
        let h = det::max(dt.value(), 0.0);
        let litres = PER_LITRE * det::max(work.value(), 0.0) / OXYGEN * 60.0;
        let ppm = det::max(air.monoxide, 0.0);
        let takes = STEWART * det::pow(ppm, POWER) * litres * h / 60.0;
        let gives = self.taken * h * core::f64::consts::LN_2 / HALF;
        self.taken = det::clamp(self.taken + takes - gives, 0.0, 100.0);
        let gone = air.oxygen <= OUT || air.carbon_dioxide >= SMOTHERS || self.taken >= COMA;
        self.under = if gone { self.under + h } else { 0.0 };
        self.air = Some(air);
    }

    /// How long they have breathed air that puts a person out, s.
    #[must_use]
    pub fn under(&self) -> Seconds {
        Seconds::new(self.under)
    }

    /// What the air is doing to them, as it was last breathed; fresh air before they have breathed any.
    #[must_use]
    pub fn breath(&self) -> Breath {
        let air = self.air.unwrap_or(Breathed::FRESH);
        let thin = det::clamp((FRESH_OXYGEN - air.oxygen) / (FRESH_OXYGEN - FAINTS), 0.0, 1.0);
        let foul = det::clamp(air.carbon_dioxide / HEADACHE, 0.0, 4.0);
        Breath {
            taken: self.taken,
            harder: 1.0 + thin + foul,
            warned: air.oxygen < THIN || air.carbon_dioxide >= 0.01 || self.taken >= ACHES || air.soot > 0.2,
            muddled: air.oxygen < MUDDLES || air.carbon_dioxide >= HEADACHE || self.taken >= CONFUSED,
            faint: air.oxygen < FAINTS || air.carbon_dioxide >= DIZZY || self.taken >= COLLAPSES,
            out: air.oxygen <= OUT || air.carbon_dioxide >= SMOTHERS || self.taken >= COMA,
            sees: Meters::new(if air.soot > 0.0 { REFLECTS / air.soot } else { f64::INFINITY }),
        }
    }
}

#[cfg(test)]
mod tests;
