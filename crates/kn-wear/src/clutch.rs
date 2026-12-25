//! Dry friction clutches: facing wear from slip energy, the bite point moving, glazing and oil
//! (`damage-wear-wear-faults.md` §2.3).
//!
//! Archard's law in energy form: a slip that dissipates E over N faces at friction μ slides F_n s = E / (μ N) on each,
//! so each facing thins by dh = k(T) E / (μ A N), with the brake pads' k(T) ([`crate::Pad`]): barely moved below the
//! fade onset, climbing steeply past it as the resin chars. A disc with a facing on each side thins by both. A plain
//! diaphragm cover keeps its clamp until the facings have worn
//! through its margin, the release fingers rising and the bite point moving up the pedal all the while, then loses
//! clamp over the next millimetre. A self-adjusting cover holds clamp and bite point until its adjuster runs out,
//! then loses clamp over half a millimetre. Friction falls straight from the fade onset (250 °C for an organic facing,
//! 450 °C for a cerametallic one, `machines-drivetrain.md` §2.2) to its hot value 150 K on, as a pad's does. Past
//! 320 °C an organic facing glazes and keeps 70 % of its friction; worn to its rivets, steel rubs on iron at μ = 0.18;
//! oil on the facings cuts friction one for one with the contamination, up to 60 %. Torque capacity is
//! τ = μ F N r_m with r_m = ⅔ (R³ − r³)/(R² − r²) (Shigley, *Mechanical Engineering Design*, ch. 16, uniform pressure).

use kn_math::det;
use kn_units::{Joules, Kelvin, Meters, NewtonMeters, Newtons};

/// The diaphragm fingers' lever ratio: release-bearing travel per unit of facing wear.
const FINGERS: f64 = 4.0;

/// A glazed facing keeps this share of its friction.
const GLAZED: f64 = 0.7;

/// How far past the fade onset friction reaches its hot value, in kelvin.
const FADE_SPAN: f64 = 150.0;

/// The share of k that the thermal term adds at the fade onset, and the rise over which it grows e-fold, in kelvin.
const CHAR: (f64, f64) = (0.05, 25.0);

/// Steel rivets on an iron face.
const RIVETS: f64 = 0.18;

/// The most oil takes off the friction.
const OIL_MAX: f64 = 0.6;

/// How the cover takes up wear.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Cover {
    /// A plain diaphragm cover, keeping its clamp for this much wear.
    Diaphragm(Meters),
    /// A self-adjusting cover, adjusting through this much wear.
    SelfAdjusting(Meters),
}

/// A single- or twin-plate dry clutch.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clutch {
    /// The facings' outer radius.
    pub outer: Meters,
    /// The facings' inner radius.
    pub inner: Meters,
    /// The friction faces, two for a single plate.
    pub faces: f64,
    /// The facing's friction coefficient, clean.
    pub friction: f64,
    /// The facing's friction coefficient once fully faded.
    pub hot_friction: f64,
    /// The temperature its friction starts to fall from.
    pub fade: Kelvin,
    /// Archard's wear coefficient below the fade onset, in m³/(N·m).
    pub wear: f64,
    /// Each facing's depth to its rivets.
    pub lining: Meters,
    /// The cover's clamp force, new.
    pub clamp: Newtons,
    /// The cover.
    pub cover: Cover,
    /// The temperature past which the facing glazes.
    pub glaze: Kelvin,
    /// Oil on the facings, from 0 (dry) to 1.
    pub oil: f64,
    /// Whether the facing has glazed.
    glazed: bool,
    /// The depth each facing has worn, in metres.
    worn: f64,
}

impl Clutch {
    /// A single-plate organic clutch: μ 0.30 fading from 250 °C to 0.15 (**estimate**: organics lose about half),
    /// k = 1 × 10⁻¹⁴ m³/(N·m), glazing past 320 °C, 1.5 mm of facing over the rivets (**estimate**), a diaphragm cover
    /// with 1.5 mm of wear margin.
    #[must_use]
    pub fn organic(outer: Meters, inner: Meters, clamp: Newtons) -> Self {
        Self {
            outer,
            inner,
            faces: 2.0,
            friction: 0.30,
            hot_friction: 0.15,
            fade: celsius(250.0),
            wear: 1e-14,
            lining: Meters::new(1.5e-3),
            clamp,
            cover: Cover::Diaphragm(Meters::new(1.5e-3)),
            glaze: celsius(320.0),
            oil: 0.0,
            glazed: false,
            worn: 0.0,
        }
    }

    /// The same clutch with sintered copper-iron buttons (cerametallic): μ 0.35, holding to 450 °C, with no resin to
    /// glaze (its melting point stands in).
    #[must_use]
    pub fn cerametallic(outer: Meters, inner: Meters, clamp: Newtons) -> Self {
        Self {
            friction: 0.35,
            hot_friction: 0.25,
            fade: celsius(450.0),
            glaze: celsius(1500.0),
            ..Self::organic(outer, inner, clamp)
        }
    }

    /// One face's area.
    #[must_use]
    pub fn area(&self) -> f64 {
        let (big, small) = (self.outer.value(), self.inner.value());
        core::f64::consts::PI * (big * big - small * small)
    }

    /// The mean friction radius under uniform pressure.
    #[must_use]
    pub fn radius(&self) -> Meters {
        let (big, small) = (self.outer.value(), self.inner.value());
        let squares = (big * big - small * small).max(1e-12);
        Meters::new(2.0 / 3.0 * (big * big * big - small * small * small) / squares)
    }

    /// Takes the heat of one slip at this facing temperature, and gives the depth each facing wore.
    ///
    /// The friction is the one the facing is rubbing at, as the brake pads' `absorb` does it: a slip of the same
    /// energy at half the friction slides twice as far, so a faded, glazed or oiled facing wears the more for it.
    /// Taken as the facing stood when the slip began, so a slip that glazes it counts from the next one on.
    pub fn slip(&mut self, energy: Joules, facing: Kelvin) -> Meters {
        let rubbing = self.friction_at(facing);
        self.glazed |= facing.value() > self.glaze.value();
        let char = CHAR.0 * det::exp((facing.value() - self.fade.value()) / CHAR.1);
        let rate = self.wear * (1.0 + char);
        let depth = rate * energy.value().abs() / (rubbing * self.area() * self.faces).max(1e-12);
        self.worn += depth;
        Meters::new(depth)
    }

    /// Fits a new driven plate of the same facing: a service insert swapped, clean and unglazed.
    pub fn renew(&mut self) {
        self.worn = 0.0;
        self.glazed = false;
        self.oil = 0.0;
    }

    /// The depth each facing has worn.
    #[must_use]
    pub const fn worn(&self) -> Meters {
        Meters::new(self.worn)
    }

    /// How much thinner the discs have grown together: every facing's wear.
    #[must_use]
    pub const fn thinned(&self) -> Meters {
        Meters::new(self.faces * self.worn)
    }

    /// Whether the facings are gone and the rivets rub.
    #[must_use]
    pub const fn on_rivets(&self) -> bool {
        self.worn >= self.lining.value()
    }

    /// Whether the facing has glazed.
    #[must_use]
    pub const fn glazed(&self) -> bool {
        self.glazed
    }

    /// The friction coefficient now, cool.
    #[must_use]
    pub fn friction_now(&self) -> f64 {
        self.friction_at(Kelvin::STANDARD_AMBIENT)
    }

    /// The friction coefficient now with its faces at `facing`.
    #[must_use]
    pub fn friction_at(&self, facing: Kelvin) -> f64 {
        let past = ((facing.value() - self.fade.value()) / FADE_SPAN).clamp(0.0, 1.0);
        let lining = self.friction + (self.hot_friction - self.friction) * past;
        let glaze = if self.glazed { GLAZED } else { 1.0 };
        let face = if self.on_rivets() { RIVETS } else { lining * glaze };
        face * (1.0 - self.oil.clamp(0.0, OIL_MAX))
    }

    /// The clamp force now.
    #[must_use]
    pub fn clamp_now(&self) -> Newtons {
        let (limit, fall) = match self.cover {
            Cover::Diaphragm(margin) => (margin.value(), 1e-3),
            Cover::SelfAdjusting(range) => (range.value(), 0.5e-3),
        };
        let share = 1.0 - ((self.worn - limit).max(0.0) / fall).min(1.0);
        Newtons::new(self.clamp.value() * share)
    }

    /// How far the bite point has moved, as release-bearing travel: the finger ratio times what the disc has
    /// thinned (a facing on each side) on a diaphragm cover, nothing on a self-adjusting one until its adjuster runs out.
    #[must_use]
    pub fn bite_shift(&self) -> Meters {
        let free = match self.cover {
            Cover::Diaphragm(_) => self.worn,
            Cover::SelfAdjusting(range) => (self.worn - range.value()).max(0.0),
        };
        Meters::new(FINGERS * self.faces * free)
    }

    /// The torque it can carry before it slips.
    #[must_use]
    pub fn capacity(&self) -> NewtonMeters {
        NewtonMeters::new(self.friction_now() * self.clamp_now().value() * self.faces * self.radius().value())
    }
}

/// `c` °C.
fn celsius(c: f64) -> Kelvin {
    Kelvin::from_celsius(c).unwrap_or(Kelvin::STANDARD_AMBIENT)
}
