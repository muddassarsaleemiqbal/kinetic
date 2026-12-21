//! Dry friction clutches: facing wear from slip energy, the bite point moving, glazing and oil
//! (`damage-wear-wear-faults.md` §2.3).
//!
//! Archard's law in energy form: a slip that dissipates E over N faces at friction μ slides F_n s = E / (μ N) on each,
//! so each facing thins by dh = k E / (μ A N). A plain diaphragm cover keeps its clamp until the facings have worn
//! through its margin, the release fingers rising and the bite point moving up the pedal all the while, then loses
//! clamp over the next millimetre. A self-adjusting cover holds clamp and bite point until its adjuster runs out,
//! then loses clamp over half a millimetre. Past 320 °C an organic facing glazes and keeps 70 % of its friction;
//! oil on the facings cuts friction one for one with the contamination, up to 60 %. Torque capacity is
//! τ = μ F N r_m with r_m = ⅔ (R³ − r³)/(R² − r²) (Shigley, *Mechanical Engineering Design*, ch. 16, uniform pressure).

use kn_units::{Joules, Kelvin, Meters, NewtonMeters, Newtons};

/// The diaphragm fingers' lever ratio: release-bearing travel per unit of facing wear.
const FINGERS: f64 = 4.0;

/// A glazed facing keeps this share of its friction.
const GLAZED: f64 = 0.7;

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
    /// Archard's wear coefficient, in m³/(N·m).
    pub wear: f64,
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
    /// A single-plate organic clutch: μ 0.30, k = 1 × 10⁻¹⁴ m³/(N·m), glazing past 320 °C, a diaphragm cover with
    /// 1.5 mm of wear margin.
    #[must_use]
    pub fn organic(outer: Meters, inner: Meters, clamp: Newtons) -> Self {
        Self {
            outer,
            inner,
            faces: 2.0,
            friction: 0.30,
            wear: 1e-14,
            clamp,
            cover: Cover::Diaphragm(Meters::new(1.5e-3)),
            glaze: Kelvin::from_celsius(320.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
            oil: 0.0,
            glazed: false,
            worn: 0.0,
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
    pub fn slip(&mut self, energy: Joules, facing: Kelvin) -> Meters {
        self.glazed |= facing.value() > self.glaze.value();
        let depth = self.wear * energy.value().abs() / (self.friction * self.area() * self.faces).max(1e-12);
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

    /// Whether the facing has glazed.
    #[must_use]
    pub const fn glazed(&self) -> bool {
        self.glazed
    }

    /// The friction coefficient now.
    #[must_use]
    pub fn friction_now(&self) -> f64 {
        let glaze = if self.glazed { GLAZED } else { 1.0 };
        self.friction * glaze * (1.0 - self.oil.clamp(0.0, OIL_MAX))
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

    /// How far the bite point has moved, as release-bearing travel: wear times the finger ratio on a diaphragm cover,
    /// nothing on a self-adjusting one until its adjuster runs out.
    #[must_use]
    pub fn bite_shift(&self) -> Meters {
        let free = match self.cover {
            Cover::Diaphragm(_) => self.worn,
            Cover::SelfAdjusting(range) => (self.worn - range.value()).max(0.0),
        };
        Meters::new(FINGERS * free)
    }

    /// The torque it can carry before it slips.
    #[must_use]
    pub fn capacity(&self) -> NewtonMeters {
        NewtonMeters::new(self.friction_now() * self.clamp_now().value() * self.faces * self.radius().value())
    }
}
