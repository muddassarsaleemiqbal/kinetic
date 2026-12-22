//! The water film on a hard surface (`weather-precip.md` §1.1). A road holds water first in its macrotexture, then as
//! a film above it. Gallaway et al. (1979, FHWA-RD-79-31) give the steady film depth above the texture under a rain
//! rate R, in SI units h = 0.01487 TXD^0.11 L^0.43 R^0.59 S^−0.42 − TXD (mm, m, mm/h). Read backwards, it gives the
//! rate a film of depth h sheds downslope, so the film fills and drains along a kinematic curve whose steady state is
//! Gallaway's depth at every rate, with time constants of about 100 s in heavy rain, inside the design's 45 to 180 s.
//! Within the texture the outflow falls linearly to nothing at half its depth (the sand-patch texture depth is the
//! texture's void volume per area, ASTM E965), so a road stays damp until it dries. Salt rides in the water and leaves
//! with what drains.
//!
//! Ice fills the texture from its floor up, so what is left of the texture over it holds less water: ice as deep as the
//! texture is a smooth sheet that all its water stands on, down to the 0.05 mm that a smooth face keeps (an estimate:
//! the texture depth of a polished one).

use kn_math::det;
use kn_units::{KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Meters, Seconds};

/// Gallaway's constant in SI units: 25.4 × 0.00338 × 25.4^−0.11 × 0.3048^−0.43 × 25.4^−0.59.
const GALLAWAY: f64 = 0.01487;

/// The shallowest cross-slope Gallaway's law is read at (`weather-precip.md` §6.2).
const FLATTEST: f64 = 0.001;

/// The density of ice, kg/m³ (Hobbs, *Ice Physics*, 1974).
const ICE_DENSITY: f64 = 917.0;

/// The texture ice leaves at the least, m.
const SMOOTH: f64 = 0.000_05;

/// The longest step the film is integrated over, s; the kinematic time constant is 20 s or more below 100 mm/h.
const SUB_STEP: f64 = 5.0;

/// A hard surface's drainage.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Road {
    /// The mean texture depth: 0.6 mm worn asphalt, 1.2 mm chip seal, 1.8 mm porous asphalt.
    pub texture: Meters,
    /// The drainage path's length, 3.5 to 10 m.
    pub drain_length: Meters,
    /// The cross-slope: 0.02 on a crowned highway, 0.005 on a flat apron.
    pub slope: f64,
}

impl Default for Road {
    fn default() -> Self {
        Self { texture: Meters::new(0.001), drain_length: Meters::new(7.0), slope: 0.02 }
    }
}

impl Road {
    /// Gallaway's factor without the rain: 0.01487 TXD^0.11 L^0.43 S^−0.42, in mm per (mm/h)^0.59.
    fn factor(&self) -> f64 {
        let texture = self.texture.value().max(1.0e-6) * 1000.0;
        GALLAWAY
            * det::pow(texture, 0.11)
            * det::pow(self.drain_length.value().max(0.1), 0.43)
            * det::pow(self.slope.max(FLATTEST), -0.42)
    }

    /// This road with `ice` frozen into its texture.
    #[must_use]
    pub fn iced(&self, ice: KilogramsPerSquareMeter) -> Self {
        let left = self.texture.value() - ice.value().max(0.0) / ICE_DENSITY;
        Self { texture: Meters::new(left.max(SMOOTH.min(self.texture.value()))), ..*self }
    }

    /// The steady film depth above the texture under `rate` of rain (Gallaway et al. 1979).
    #[must_use]
    pub fn equilibrium(&self, rate: KilogramsPerSquareMeterSecond) -> Meters {
        let mm_per_hour = rate.value().max(0.0) * 3600.0;
        let texture = self.texture.value() * 1000.0;
        Meters::new((self.factor() * det::pow(mm_per_hour, 0.59) - texture).max(0.0) / 1000.0)
    }

    /// The rate a road holding `water` sheds downslope: Gallaway's law read backwards above the texture, and a
    /// straight line down to nothing at half the texture's depth within it.
    #[must_use]
    pub fn outflow(&self, water: KilogramsPerSquareMeter) -> KilogramsPerSquareMeterSecond {
        let depth = water.value().max(0.0);
        let texture = self.texture.value() * 1000.0;
        let sheds = |total: f64| det::pow(total / self.factor(), 1.0 / 0.59) / 3600.0;
        let rate = if depth >= texture {
            sheds(depth)
        } else {
            sheds(texture) * ((depth - 0.5 * texture) / (0.5 * texture)).max(0.0)
        };
        KilogramsPerSquareMeterSecond::new(rate)
    }
}

/// The water, ice and salt on a hard surface, per area.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Film {
    /// Liquid water, in the texture and above it (1 kg/m² is 1 mm).
    pub water: KilogramsPerSquareMeter,
    /// Ice: black ice frozen from the film and glaze from freezing rain.
    pub ice: KilogramsPerSquareMeter,
    /// De-icing salt (sodium chloride), dissolved in the water or lying dry.
    pub salt: KilogramsPerSquareMeter,
}

impl Film {
    /// The film's depth above what `road`'s texture its ice leaves: what tyres must push aside.
    #[must_use]
    pub fn above(&self, road: &Road) -> Meters {
        Meters::new((self.water.value() / 1000.0 - road.iced(self.ice).texture.value()).max(0.0))
    }

    /// Rain of `rate` falling for `dt` while the film drains down `road` and dries at `drying`; returns what ran off.
    pub fn step(
        &mut self,
        road: &Road,
        dt: Seconds,
        rate: KilogramsPerSquareMeterSecond,
        drying: KilogramsPerSquareMeterSecond,
    ) -> KilogramsPerSquareMeter {
        let road = road.iced(self.ice);
        let mut left = dt.value().max(0.0);
        let mut runoff = 0.0;
        while left > 0.0 {
            let step = left.min(SUB_STEP);
            left -= step;
            let water = self.water.value();
            let shed = (road.outflow(self.water).value() * step).min(water);
            let dried = (drying.value().max(0.0) * step).min(water - shed);
            let after = water - shed - dried + rate.value().max(0.0) * step;
            if water > 0.0 {
                self.salt = KilogramsPerSquareMeter::new(self.salt.value() * (1.0 - shed / water).max(0.0));
            }
            self.water = KilogramsPerSquareMeter::new(after.max(0.0));
            runoff += shed;
        }
        KilogramsPerSquareMeter::new(runoff)
    }
}

#[cfg(test)]
mod tests;
