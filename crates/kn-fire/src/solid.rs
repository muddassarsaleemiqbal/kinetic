//! Solid things that catch fire (`damage-wear-impacts.md` §7.1–7.2): a tyre, a plastic tank or mudguard, a plank. Each takes
//! the heat that falls on it, lights once its surface is hot enough, and burns over a growing face until it is used up.
//!
//! - **Heating.** The surface of a thick solid under a net flux `q″` warms as `(T − T₀)² = (4/π) q″² t / (k ρ c)` (Quintiere,
//!   *Fundamentals of Fire Phenomena*, 2006, ch. 7). Taken step by step with what the surface loses at its temperature by
//!   radiation and to the air, that also gives the flux below which it never lights: 16 kW/m² for rubber at its ignition
//!   temperature, where tests on rubbers have 20 to 30 (Alvares, Hasegawa and Staggs, *Fire Technology* 52, 2016).
//! - **Lighting.** With a flame or sparks at its surface it lights at its piloted ignition temperature; with none, only
//!   [`UNPILOTED`] hotter (the same tests: about 400 and 600 °C).
//! - **Burning.** It burns at its rate per square metre over the face alight, which spreads the faster the nearer the rest is
//!   to lighting (de Ris's form, `v ∝ (T_ig − T)⁻²`).

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Kelvin, Kilograms, Seconds, SquareMeters, Watts};

/// How much hotter a surface has to be to light with no flame or spark near it, K.
pub const UNPILOTED: f64 = 200.0;
/// The Stefan–Boltzmann constant, W/(m²·K⁴).
const SIGMA: f64 = 5.670_374e-8;
/// A hot surface's convective loss to still air, W/(m²·K) (estimate).
const AIR: f64 = 15.0;
/// How fast flame creeps over a surface at 20 °C, m/s (estimate).
const CREEP: f64 = 0.5e-3;
/// The most it runs, over a surface about to light, m/s (estimate).
const RUNS: f64 = 0.03;
/// The face a flame lights first, m².
const FIRST: f64 = 0.01;

/// What a solid thing is made of, as fire sees it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stuff {
    /// The surface temperature it lights at with a flame near.
    pub ignition: Kelvin,
    /// Its thermal inertia `k ρ c` near it, W²·s/(m⁴·K²).
    pub inertia: f64,
    /// Its mass burning rate, kg/(m²·s).
    pub rate: f64,
    /// Its heat of combustion, J/kg, and the burning's efficiency.
    pub heat: (f64, f64),
}

const fn kelvin(k: f64) -> Kelvin {
    match Kelvin::new(k) {
        Some(k) => k,
        None => Kelvin::ABSOLUTE_ZERO,
    }
}

impl Stuff {
    /// Tyre rubber: SBR's ignition temperature and inertia (Harper 2004, in the University of Central Florida's thermal
    /// properties database: 664 K, 0.78 (kJ/(m²·K))²/s); 0.025 kg/(m²·s) and 32 MJ/kg (the design's §7.2), efficiency
    /// 0.8 (estimate).
    pub const RUBBER: Self = Self { ignition: kelvin(664.0), inertia: 0.78e6, rate: 0.025, heat: (32e6, 0.8) };
    /// Polypropylene and polyethylene, a machine's tanks, guards and covers (the same: 640 to 653 K, 0.53 to 1.8); 0.020
    /// kg/(m²·s) and 43 MJ/kg, efficiency 0.85 (estimates).
    pub const PLASTIC: Self = Self { ignition: kelvin(645.0), inertia: 1.2e6, rate: 0.020, heat: (43e6, 0.85) };
    /// Dry softwood (Janssens 1991, the same database: 623 K, 0.16); 0.011 kg/(m²·s) and 13 MJ/kg of what burns off,
    /// efficiency 0.9 (estimates).
    pub const WOOD: Self = Self { ignition: kelvin(623.0), inertia: 0.16e6, rate: 0.011, heat: (13e6, 0.9) };

    /// The net flux its surface keeps at `t` K of `flux` falling on it, in air at `air` K, W/m².
    fn keeps(flux: f64, t: f64, air: f64) -> f64 {
        let fourth = |t: f64| t * t * t * t;
        flux - SIGMA * (fourth(t) - fourth(air)) - AIR * (t - air)
    }

    /// The flux it takes to light it at all with a flame near, in air at `air`, W/m².
    #[must_use]
    pub fn critical(&self, air: Kelvin) -> f64 {
        -Self::keeps(0.0, self.ignition.value(), air.value())
    }
}

/// A solid thing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Solid {
    /// What it is made of.
    pub stuff: Stuff,
    /// How much of it can burn is left.
    pub mass: Kilograms,
    /// The whole face it has to burn.
    pub face: SquareMeters,
    /// Its surface's temperature where it is not alight, K.
    surface: f64,
    /// The face alight, m².
    alight: f64,
}

impl Solid {
    /// One of `mass` and `face`, at `t`.
    #[must_use]
    pub const fn new(stuff: Stuff, mass: Kilograms, face: SquareMeters, t: Kelvin) -> Self {
        Self { stuff, mass, face, surface: t.value(), alight: 0.0 }
    }

    /// Its surface's temperature.
    #[must_use]
    pub fn surface(&self) -> Kelvin {
        Kelvin::new(self.surface).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The face alight.
    #[must_use]
    pub const fn alight(&self) -> SquareMeters {
        SquareMeters::new(self.alight)
    }

    /// Whether it burns.
    #[must_use]
    pub fn burns(&self) -> bool {
        self.alight > 0.0
    }

    /// Puts it out: powder's or water's work. Its surface stays as hot as it is.
    pub fn quench(&mut self) {
        self.alight = 0.0;
    }

    /// Water or foam on it: `watts` taken off its face over `dt`.
    pub fn cool(&mut self, watts: Watts, air: Kelvin, dt: Seconds) {
        self.warm(-watts.value() / self.face.value().max(1e-6), air.value(), dt.value());
    }

    /// Warms its surface by a net flux `net` for `dt`: the thick solid's law, as a rate of `(T − T₀)²`; no colder than the air.
    fn warm(&mut self, net: f64, air: f64, dt: f64) {
        let over = (self.surface - air).max(0.0);
        let square = over * over + 4.0 / PI * net * net.abs() / self.stuff.inertia * dt;
        self.surface = air + det::sqrt(square.max(0.0));
    }

    /// One step of `dt` with `flux` falling on it (W/m²), a flame or sparks at its surface or not (`pilot`), in air at `air`
    /// with `oxygen` the share of its free rate that the air lets it burn at: the heat it gives.
    pub fn step(&mut self, flux: f64, pilot: bool, (air, oxygen): (Kelvin, f64), dt: Seconds) -> Watts {
        let (t, air) = (dt.value(), air.value());
        self.warm(Stuff::keeps(flux, self.surface, air), air, t);
        let lights = self.stuff.ignition.value();
        let needs = if pilot || self.burns() { lights } else { lights + UNPILOTED };
        if self.mass.value() <= 0.0 || oxygen <= 0.0 {
            self.alight = 0.0;
            return Watts::new(0.0);
        }
        let face = self.face.value();
        if self.surface >= needs {
            // A flame lights it where it touches; hot enough to need none, half of it goes up at once.
            self.alight = self.alight.max(if pilot || self.burns() { FIRST.min(face) } else { 0.5 * face });
        }
        if !self.burns() {
            return Watts::new(0.0);
        }
        let share = ((lights - 293.15) / (lights - self.surface).max(1.0)).max(1.0);
        let creep = (CREEP * share * share).min(RUNS);
        let radius = det::sqrt(self.alight / PI) + creep * t;
        self.alight = (PI * radius * radius).min(face);
        let burnt = (self.stuff.rate * self.alight * oxygen.min(1.0) * t).min(self.mass.value());
        self.mass -= Kilograms::new(burnt);
        let (heat, efficiency) = self.stuff.heat;
        Watts::new(heat * efficiency * burnt / t.max(1e-12))
    }
}

#[cfg(test)]
mod tests;
