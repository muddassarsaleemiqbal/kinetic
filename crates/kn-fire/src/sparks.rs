//! The sparks a grinder, a blade on stone or a dragging chain throws, and what they light (`damage-wear-impacts.md` §7).
//!
//! A spark is a fleck of hot metal. It flies, it cools in the air, and where it lands in fine fuel it lights it only if it is both hot enough and large enough.
//!
//! - **Hot and large.** S. L. Manzello and others' and D. J. Urban's drop tests put metal spheres of 2 to 11 mm at 575 to 1,100 °C on powdered cellulose (Urban, PhD thesis, Berkeley, 2017):
//!   nothing lit at 575 °C, nothing of 2 mm lit at any temperature tried, and up to 11 mm lit from about 600 °C. A fleck has to hold its heat long enough to dry and light the fuel under it, so the
//!   boundary is a hyperbola in its size, `T = T∞ + K / d` ([`lights_at`]), fitted to those two ends.
//! - **Fine fuel, as wet as it is**, takes longer to dry and light, so the boundary rises with the water in it by Rothermel's heat of preignition, as [`super::Kindling`] has it.
//! - **A burning spark is another thing.** The boundary above is for a fleck that has only the heat in it; one that is still burning when it lands goes on making heat in the fuel, and lights it however small it
//!   is, as long as the fuel is not too wet. Bell's drops of mild steel sparks lit grass at every moisture he tried, up to 80 %, in two of five drops at the wettest; here they light up to 60 %, an
//!   estimate. A fleck burns from its surface in, so a small one burns out first: 0.5 s for a grinder's 0.2 mm ([`BURNS_AWAY`]), after which it is a hot fleck like any other.
//!
//! - **A steel spark burns.** Ground mild steel flecks are small (0.06 to 0.8 mm; T. Bell, MSc thesis, Berkeley, 2015) and would be far under the boundary cold, but they burn in the air as they fly,
//!   at iron's own flame, and they light dry grass: that thesis lit dry cheatgrass in 19 of 27 drops of mild steel sparks, and in 2 of 54 with stainless, which does not burn so. So a spark's
//!   material says whether it burns ([`Metal`]), and a burning one flies at the temperature its own burning holds it at.
//! - **In flight** it cools by convection, `Nu = 2 + 0.6 √Re ∛Pr` (W. E. Ranz and W. R. Marshall 1952), and falls and slows by air's drag; radiation is left out, which that thesis found two orders
//!   of magnitude smaller.
//!
//! Bell, T. (2015). *An Experimental Study of Hot Particle Ignition of Natural Fuel Beds*. MSc thesis, University of California, Berkeley.
//!
//! Urban, J. L. (2017). *Spot Ignition of Natural Fuels by Hot Metal Particles*. PhD thesis, University of California, Berkeley.

use kn_math::det;
use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds};

/// The boundary's two numbers: the temperature the largest flecks light from, °C, and how much hotter a fleck of 1 mm must be, °C·mm. From Urban's two ends: 2 mm does not light at 1,100 °C, 11 mm lights at 600.
const COOLEST: f64 = 578.0;
const SMALLER: f64 = 1_044.0;
/// The water in the fuel of those tests, and what drying and lighting a kilogram of it take, kJ (Rothermel's, as `kindling` has them).
const TRIED: f64 = 0.07;
const LIGHTS: [f64; 2] = [581.0, 2_596.0];
/// How much hotter than the air a fleck must be, over what the tests' fuel asked, where the fuel holds more water: its heat of preignition again.
/// How fast a burning fleck burns in from its surface, m/s, and the wettest fuel one lights (estimates, after Bell).
pub const BURNS_AWAY: f64 = 4e-4;
const SOAKED: f64 = 0.6;
/// Air: its density, kg/m³, its conductivity, W/(m·K), its kinematic viscosity, m²/s, and its Prandtl number, all at about 100 °C, the film over a flying spark.
const AIR: [f64; 4] = [0.95, 0.031, 2.3e-5, 0.70];
/// Gravity, m/s², and a sphere's drag coefficient at the Reynolds numbers a spark flies at.
const GRAVITY: f64 = 9.806_65;
const DRAG: f64 = 0.47;

/// What a spark is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Metal {
    /// Mild steel, which burns in the air as it flies: a grinder's or a blade's sparks, and a chain's.
    Steel,
    /// Stainless steel, aluminium or copper, which fly as hot metal and no more.
    Dead,
}

impl Metal {
    /// What it weighs, kg/m³, and its heat, J/(kg·K).
    const fn stuff(self) -> [f64; 2] {
        match self {
            Self::Steel => [7_850.0, 600.0],
            Self::Dead => [7_900.0, 550.0],
        }
    }

    /// The temperature its own burning holds a fleck at, where it burns: iron burning in air, an estimate from the white of a grinder's sparks and iron's boiling point.
    const fn burns_at(self) -> Option<f64> {
        match self {
            Self::Steel => Some(2_000.0),
            Self::Dead => None,
        }
    }
}

/// How hot a fleck `across` has to be to light fine fuel with `moisture` of its dry weight in water, as a temperature; none for one so large that any glow lights it, which nothing here is.
#[must_use]
pub fn lights_at(across: Meters, moisture: f64) -> Kelvin {
    let [dry, water] = LIGHTS;
    let wetter = (dry + water * det::max(moisture, 0.0)) / (dry + water * TRIED);
    let air = Kelvin::STANDARD_AMBIENT.to_celsius();
    let over = COOLEST + SMALLER / det::max(across.value() * 1e3, 1e-3) - air;
    Kelvin::new(air + over * wetter + 273.15).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// A fleck of hot metal in the air.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spark {
    /// What it is.
    pub metal: Metal,
    /// How wide it is.
    pub across: Meters,
    /// How hot it is.
    pub hot: Kelvin,
    /// How much of it is left to burn, m of its radius; 0 in one that never burned or has burned out.
    pub burning: f64,
    /// Where it is, m, along the ground and up.
    pub at: [f64; 2],
    /// How fast it goes, m/s, along the ground and up.
    pub goes: [f64; 2],
}

impl Spark {
    /// A fleck of `metal` `across`, thrown at `speed` from `high` up, rising at `angle` rad, as hot as its making leaves it (what it burns at, or `hot`).
    #[must_use]
    pub fn thrown(
        metal: Metal,
        across: Meters,
        (speed, angle): (MetersPerSecond, f64),
        high: Meters,
        hot: Kelvin,
    ) -> Self {
        let burning = metal.burns_at().map_or(hot, |c| Kelvin::new(c + 273.15).unwrap_or(hot));
        let (sin, cos) = det::sin_cos(angle);
        Self {
            metal,
            across,
            hot: burning,
            burning: if metal.burns_at().is_some() { 0.5 * across.value() } else { 0.0 },
            at: [0.0, high.value()],
            goes: [speed.value() * cos, speed.value() * sin],
        }
    }

    /// How fast it goes, m/s.
    #[must_use]
    pub fn speed(&self) -> MetersPerSecond {
        MetersPerSecond::new(det::hypot(self.goes[0], self.goes[1]))
    }

    /// How quickly the air takes its heat, W/(m²·K): Ranz and Marshall's over its own width.
    #[must_use]
    pub fn carries(&self) -> f64 {
        let [_, conduct, viscosity, prandtl] = AIR;
        let d = det::max(self.across.value(), 1e-6);
        let re = self.speed().value() * d / viscosity;
        let nu = 2.0 + 0.6 * det::sqrt(re) * det::pow(prandtl, 1.0 / 3.0);
        nu * conduct / d
    }

    /// `dt` of its flight through air at `air`, m/s along the ground where it blows: it slows, falls and cools, and a burning one stays at its own temperature. Whether it is still in the air.
    pub fn step(&mut self, air: (Kelvin, f64), dt: Seconds) -> bool {
        let (around, wind) = air;
        let [density, ..] = AIR;
        let [weight, heat] = self.metal.stuff();
        let d = det::max(self.across.value(), 1e-6);
        let h = dt.value();
        // Drag on a sphere: `3 C ρ |v| v / (4 ρ_s d)` a kilogram of it.
        let [along, up] = self.goes;
        let past = [along - wind, up];
        let fast = det::max(det::hypot(past[0], past[1]), 0.0);
        let slows = 0.75 * DRAG * density * fast / (weight * d);
        let goes = [along - slows * past[0] * h, up - (slows * past[1] + GRAVITY) * h];
        self.at = [self.at[0] + goes[0] * h, self.at[1] + goes[1] * h];
        self.goes = goes;
        if self.burning > 0.0 {
            self.burning = det::max(self.burning - BURNS_AWAY * h, 0.0);
        }
        if self.burning <= 0.0 {
            // Lumped: `dT/dt = −6 h (T − T∞) / (ρ c d)`.
            let cools = 6.0 * self.carries() / (weight * heat * d);
            let gap = (self.hot.value() - around.value()) * det::exp(-cools * h);
            self.hot = Kelvin::new(around.value() + gap).unwrap_or(self.hot);
        }
        self.at[1] > 0.0
    }

    /// Whether it is still burning.
    #[must_use]
    pub fn burns(&self) -> bool {
        self.burning > 0.0
    }

    /// Whether it lights fine fuel with `moisture` in it where it lands: one still burning lights anything that is not soaked, and one that has only its heat must be hot and large enough.
    #[must_use]
    pub fn lights(&self, moisture: f64) -> bool {
        if self.burns() {
            return moisture <= SOAKED;
        }
        self.hot.value() >= lights_at(self.across, moisture).value()
    }

    /// How far it flies from `high` up before it comes down, m, through still air at `around`, and how hot it is then: its flight stepped at `dt`, up to a minute. It is left as it landed.
    pub fn flight(&mut self, around: Kelvin, dt: Seconds) -> (Meters, Kelvin) {
        let steps = (0..600_000).take_while(|n| f64::from(*n) * det::max(dt.value(), 1e-4) < 60.0).count();
        for _ in 0..steps {
            if !self.step((around, 0.0), dt) {
                break;
            }
        }
        (Meters::new(self.at[0]), self.hot)
    }
}

#[cfg(test)]
mod tests;
