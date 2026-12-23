//! Fuel spilt on the ground, burning or not (`damage-wear-impacts.md` §7.1–7.2): what a leak feeds it, what the fire and
//! the ground take, and so how far it lies.
//!
//! - **Spreading.** Nothing holds a spill together but its own depth: it runs out until it is [`THIN`] deep (Zhao, Huang,
//!   Jomaas, Zhong and Li, *Fire Safety Journal* 91, 2017: 0.46 to 0.51 mm in four spills), its edge no faster than [`EDGE`], or until it
//!   fills the hollow it lies in, where it deepens.
//! - **On water.** A jet played into it goes under it, and fuel on water lies a third as thick ([`AFLOAT`]): the same litres burn over three
//!   times the ground.
//! - **Burning.** A film burns at 0.89 of the deep pool's rate (the same paper): part of its heat goes into the ground. So a
//!   leak burns over the area that uses up what it brings, `A = ṁ / ṁ″`, and dies back to it if it had spread further.
//! - **Soaking in.** Ground that takes liquid takes it from under the whole spill; what has gone in no longer burns here.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{
    Kilograms, KilogramsPerSecond, KilogramsPerSquareMeterSecond, MetersPerSecond, Seconds, SquareMeters, Watts,
};

use crate::pool::{Fuel, Pool};

/// The depth a free spill runs out to, m.
pub const THIN: f64 = 0.48e-3;
/// The depth it runs out to on water, m (**estimate**), the water that floats a square metre of it, kg, and how long that takes to run off, s.
pub const AFLOAT: f64 = 0.16e-3;
const UNDER: f64 = 1.5;
const DRAINS: f64 = 60.0;
/// A film's burning rate over a deep pool's.
const FILM: f64 = 0.89;
/// The depth from which a pool burns as a deep one, m (estimate).
const DEEP: f64 = 5e-3;
/// How fast a spill's edge runs out, m/s (estimate).
const EDGE: f64 = 0.15;

/// A spill.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spill {
    /// What was spilt.
    pub fuel: Fuel,
    /// How much of it lies there.
    pub mass: Kilograms,
    /// The hollow, sump or bund it lies in, if it lies in one: it covers no more than that.
    pub hollow: Option<SquareMeters>,
    /// How far it lies.
    area: f64,
    /// The share of it with water under it.
    #[serde(default)]
    afloat: f64,
}

impl Spill {
    /// None yet, on open ground or in a `hollow`.
    #[must_use]
    pub const fn new(fuel: Fuel, hollow: Option<SquareMeters>) -> Self {
        Self { fuel, mass: Kilograms::new(0.0), hollow, area: 0.0, afloat: 0.0 }
    }

    /// `mass` of it, already run out as far as it goes.
    #[must_use]
    pub fn lying(fuel: Fuel, mass: Kilograms, hollow: Option<SquareMeters>) -> Self {
        let mut out = Self { mass, ..Self::new(fuel, hollow) };
        out.area = out.reach();
        out
    }

    /// The depth it runs out to, m.
    fn thin(&self) -> f64 {
        THIN + (AFLOAT - THIN) * self.afloat
    }

    /// The share of it that floats on water played into it.
    #[must_use]
    pub const fn afloat(&self) -> f64 {
        self.afloat
    }

    /// `water` a square metre a second played into it for `dt`, which runs off again in its time.
    pub fn floats(&mut self, water: KilogramsPerSquareMeterSecond, dt: Seconds) {
        let t = dt.value();
        self.afloat = ((self.afloat + water.value().max(0.0) / UNDER * t) / (1.0 + t / DRAINS)).min(1.0);
    }

    /// How far its mass lets it lie, m².
    fn reach(&self) -> f64 {
        let free = self.mass.value().max(0.0) / (self.fuel.density * self.thin());
        self.hollow.map_or(free, |h| free.min(h.value().max(0.0)))
    }

    /// The area it covers.
    #[must_use]
    pub const fn area(&self) -> SquareMeters {
        SquareMeters::new(self.area)
    }

    /// Its depth, m.
    #[must_use]
    pub fn depth(&self) -> f64 {
        self.mass.value().max(0.0) / (self.fuel.density * self.area.max(1e-9))
    }

    /// As a pool of its area.
    #[must_use]
    pub const fn pool(&self) -> Pool {
        Pool { fuel: self.fuel, area: SquareMeters::new(self.area) }
    }

    /// The share of the deep pool's rate it burns at: a film's, rising to a deep pool's.
    #[must_use]
    pub fn film(&self) -> f64 {
        let deep = ((self.depth() - THIN) / (DEEP - THIN)).clamp(0.0, 1.0);
        FILM + (1.0 - FILM) * deep
    }

    /// One step of `dt` with `leak` running into it, burning at `burns` of its free rate (nothing unlit, the bare share by
    /// the oxygen's), the ground drinking `soaks` metres a second: the heat it gives.
    pub fn step(&mut self, leak: KilogramsPerSecond, burns: f64, soaks: MetersPerSecond, dt: Seconds) -> Watts {
        let t = dt.value();
        self.mass += Kilograms::new(leak.value().max(0.0) * t);
        // No more burns than lies there.
        let wanted = self.pool().burning_rate() * self.film() * burns.clamp(0.0, 1.0) * t;
        let burnt = wanted.min(self.mass.value());
        self.mass -= Kilograms::new(burnt);
        let drunk = (soaks.value().max(0.0) * self.area * self.fuel.density * t).min(self.mass.value());
        self.mass -= Kilograms::new(drunk);
        let radius = det::sqrt(self.area / PI) + EDGE * t;
        self.area = self.reach().min(PI * radius * radius);
        Watts::new(self.fuel.efficiency * self.fuel.heat * burnt / t.max(1e-12))
    }
}

#[cfg(test)]
mod tests;
