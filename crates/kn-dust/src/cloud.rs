//! Clouds of dust: puffs that go with the air, spread in it, settle, and hide what is behind them.
//!
//! Each puff is a Gaussian cloud over the ground and its mirror under it. It spreads by the air's turbulence as Taylor's
//! theorem has it for a young cloud, its width growing by the turbulent speed: a tenth of the wind sideways and a sixteenth
//! up, a neutral day's (Briggs' open country at short range, in Hanna, Briggs & Hosker, *Handbook on Atmospheric Diffusion*,
//! 1982, table 4.5: σ_y 0.08 x, σ_z 0.06 x), and never less than still air's stirring by what raised it. What touches the ground
//! stays there at the rate its grains fall. Puffs raised in one place join, so a road's plume is a string of some tens of them.

use kn_math::{DVec3, det};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, PerMeter, Seconds};

/// How a cloud spreads across and up, a metre for each metre of wind.
const ACROSS: f64 = 0.08;
const UP: f64 = 0.06;
/// How fast it spreads where no wind blows, m/s.
const STILL: f64 = 0.1;

/// What a cloud is made of.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grain {
    /// How wide a middling one is.
    pub wide: Meters,
    /// Its own density.
    pub density: KilogramsPerCubicMeter,
    /// How fast it falls through still air.
    pub falls: MetersPerSecond,
}

impl Grain {
    /// Mineral dust: under 30 µm, half of it over 12, which falls as Stokes has it, `ρ g d² / 18 μ`.
    pub const DUST: Self = Self {
        wide: Meters::new(12e-6),
        density: KilogramsPerCubicMeter::new(2_650.0),
        falls: MetersPerSecond::new(0.0115),
    };
    /// Powder snow blown off the ground: broken crystals of 100 µm (Pomeroy & Male, *Journal of Glaciology* 34(116), 1988, have 200 at the ground and 80 at 2 m), at a drag for spheres' 0.25 m/s.
    pub const POWDER: Self = Self {
        wide: Meters::new(100e-6),
        density: KilogramsPerCubicMeter::new(917.0),
        falls: MetersPerSecond::new(0.25),
    };
    /// Spray torn off water: drops of 150 µm, at a drag for spheres' 0.5 m/s (an estimate of what hangs, not of what falls straight back).
    pub const SPRAY: Self = Self {
        wide: Meters::new(150e-6),
        density: KilogramsPerCubicMeter::new(1_000.0),
        falls: MetersPerSecond::new(0.5),
    };

    /// How much of the light a metre of air with `hangs` of it hides: grains far wider than light is long hide twice their shadows, `3 C / (ρ d)`.
    #[must_use]
    pub fn veil(&self, hangs: KilogramsPerCubicMeter) -> PerMeter {
        PerMeter::new(3.0 * hangs.value() / (self.density.value() * self.wide.value()))
    }
}

impl Default for Grain {
    fn default() -> Self {
        Self::DUST
    }
}

/// The share of the grains in a raindrop's way it catches, and a middling drop's width, m.
const CATCHES: f64 = 0.5;
const DROP: f64 = 1.5e-3;
/// The most puffs a cloud keeps, and the least dust one is kept for, kg.
const MOST: usize = 512;
const LEAST: f64 = 1e-6;
/// How near a new puff joins one, in that one's widths.
const JOINS: f64 = 1.0;

/// One puff.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Puff {
    /// Its middle.
    pub at: DVec3,
    /// How wide it is sideways and up and down: its Gaussian's deviations.
    pub wide: [Meters; 2],
    /// Its dust.
    pub mass: Kilograms,
    /// How fast it goes: the air at its middle as it last stepped, m/s.
    pub goes: DVec3,
}

/// The dust in the air over a piece of ground.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cloud {
    puffs: Vec<Puff>,
    fallen: f64,
    grain: Grain,
}

impl Cloud {
    /// An empty one of `grain`.
    #[must_use]
    pub const fn of(grain: Grain) -> Self {
        Self { puffs: Vec::new(), fallen: 0.0, grain }
    }

    /// What it is made of.
    #[must_use]
    pub const fn grain(&self) -> &Grain {
        &self.grain
    }

    /// Its puffs, oldest first.
    #[must_use]
    pub fn puffs(&self) -> &[Puff] {
        &self.puffs
    }

    /// The dust hanging in the air.
    #[must_use]
    pub fn hangs(&self) -> Kilograms {
        Kilograms::new(self.puffs.iter().map(|p| p.mass.value()).sum())
    }

    /// The dust that has come down again since the start.
    #[must_use]
    pub const fn fallen(&self) -> Kilograms {
        Kilograms::new(self.fallen)
    }

    /// Raises `puff`: into one already there if it lies within that one's width and is about as wide, or as a new one, the
    /// faintest joined to its neighbour to make room.
    pub fn raise(&mut self, puff: Puff) {
        if puff.mass.value() <= 0.0 || !puff.mass.value().is_finite() || !puff.at.is_finite() {
            return;
        }
        let joins = |p: &&mut Puff| {
            let [side, high] = p.wide.map(|w| w.value().max(1e-3));
            let d = p.at - puff.at;
            let off = (d.x * d.x + d.z * d.z) / (side * side) + d.y * d.y / (high * high);
            off < JOINS * JOINS && side < 2.0 * puff.wide[0].value()
        };
        if let Some(p) = self.puffs.iter_mut().rev().find(joins) {
            p.join(&puff);
            return;
        }
        if self.puffs.len() >= MOST {
            self.make_room();
        }
        self.puffs.push(puff);
    }

    /// Joins the faintest puff to the one nearest it.
    fn make_room(&mut self) {
        let mass = |p: &Puff| p.mass.value();
        let faintest = self.puffs.iter().enumerate().min_by(|a, b| mass(a.1).total_cmp(&mass(b.1))).map(|(k, _)| k);
        let Some(faint) = faintest.map(|k| self.puffs.remove(k)) else { return };
        let far = |p: &Puff| (p.at - faint.at).length_squared();
        if let Some(near) = self.puffs.iter_mut().min_by(|a, b| far(a).total_cmp(&far(b))) {
            near.join(&faint);
        }
    }

    /// `dt` passes: each puff goes with the air at its middle, `wind`, over the ground at the height `ground` has there.
    pub fn step(&mut self, dt: Seconds, wind: impl Fn(DVec3) -> DVec3, ground: impl Fn(DVec3) -> Meters) {
        let dt = dt.value();
        let falls = self.grain.falls.value();
        for p in &mut self.puffs {
            let air = wind(p.at);
            let floor = ground(p.at).value();
            let blows = det::hypot(air.x, air.z);
            let [side, high] = p.wide.map(Meters::value);
            p.goes = air;
            p.at += air * dt;
            p.at.y = (p.at.y - falls * dt).max(floor);
            p.wide = [
                Meters::new(side + (ACROSS * blows).max(STILL) * dt),
                Meters::new(high + (UP * blows).max(0.5 * STILL) * dt),
            ];
            // What lies on the ground, twice the Gaussian's there for its mirror, comes down as fast as its grains fall.
            let up = (p.at.y - floor) / high.max(1e-3);
            let lies = 2.0 * det::exp(-0.5 * up * up) / (det::sqrt(core::f64::consts::TAU) * high.max(1e-3));
            let kept = det::exp(-falls * lies * dt);
            self.fallen += p.mass.value() * (1.0 - kept);
            p.mass = Kilograms::new(p.mass.value() * kept);
        }
        let fallen = &mut self.fallen;
        self.puffs.retain(|p| {
            let stays = p.mass.value() > LEAST;
            *fallen += if stays { 0.0 } else { p.mass.value() };
            stays
        });
    }

    /// `dt` of rain falling through it at `rain`: each drop sweeps the grains out of its way, `Λ = 3 E R / 2 D` of them a second
    /// (Seinfeld & Pandis, *Atmospheric Chemistry and Physics*, 2006, §20.3).
    pub fn washed(&mut self, rain: MetersPerSecond, dt: Seconds) {
        let kept = det::exp(-1.5 * CATCHES * rain.value() / DROP * dt.value());
        for p in &mut self.puffs {
            self.fallen += p.mass.value() * (1.0 - kept);
            p.mass = Kilograms::new(p.mass.value() * kept);
        }
    }

    /// The dust in the air at `point`, `ground` the ground's height under it.
    #[must_use]
    pub fn at(&self, point: DVec3, ground: Meters) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(self.puffs.iter().map(|p| p.at_point(point, ground.value())).sum())
    }

    /// How much of the light from `from` comes through to `to`: 1 in clear air, 0 behind a wall of dust.
    #[must_use]
    pub fn lets_through(&self, from: DVec3, to: DVec3) -> f64 {
        let hides = self.grain.veil(KilogramsPerCubicMeter::new(1.0)).value();
        det::exp(-hides * self.puffs.iter().map(|p| p.along(from, to)).sum::<f64>())
    }
}

/// How much of the light a metre of air with `dust` hanging in it hides ([`Grain::veil`]). A thing is lost to sight where a fiftieth of its light is left (Koschmieder).
#[must_use]
pub fn veil(dust: KilogramsPerCubicMeter) -> PerMeter {
    Grain::DUST.veil(dust)
}

/// How far one sees through `dust`: `ln 50 / σ`.
#[must_use]
pub fn sight(dust: KilogramsPerCubicMeter) -> Meters {
    Meters::new(3.912 / veil(dust).value().max(1e-9))
}

impl Puff {
    /// How much of the light a metre of its middle hides, made of `grain`.
    #[must_use]
    pub fn veil(&self, grain: &Grain) -> PerMeter {
        let [s, h] = self.wide.map(|w| w.value().max(1e-3));
        let tau = core::f64::consts::TAU;
        grain.veil(KilogramsPerCubicMeter::new(self.mass.value() / (tau * det::sqrt(tau) * s * s * h)))
    }

    /// Takes `new` in, middle and spread as the two have together.
    fn join(&mut self, new: &Self) {
        let (a, b) = (self.mass.value(), new.mass.value());
        let (ka, kb) = (a / (a + b), b / (a + b));
        let d = new.at - self.at;
        let apart = [0.5 * (d.x * d.x + d.z * d.z), d.y * d.y];
        for ((w, n), d2) in self.wide.iter_mut().zip(new.wide).zip(apart) {
            *w = Meters::new(det::sqrt(ka * w.value() * w.value() + kb * n.value() * n.value() + ka * kb * d2));
        }
        self.at += d * kb;
        self.goes += (new.goes - self.goes) * kb;
        self.mass = Kilograms::new(a + b);
    }

    /// Its dust at `point` over the ground at `ground`, kg/m³.
    fn at_point(&self, point: DVec3, ground: f64) -> f64 {
        let [s, h] = self.wide.map(|w| w.value().max(1e-3));
        let d = point - self.at;
        let side = det::exp(-0.5 * (d.x * d.x + d.z * d.z) / (s * s));
        let mirror = point.y - ground + self.at.y - ground;
        let high = det::exp(-0.5 * d.y * d.y / (h * h)) + det::exp(-0.5 * mirror * mirror / (h * h));
        let tau = core::f64::consts::TAU;
        self.mass.value() * side * high / (tau * det::sqrt(tau) * s * s * h)
    }

    /// Its dust along the line from `a` to `b`, kg/m²: a Gaussian along any line, by its error function, its mirror under the
    /// ground left out.
    fn along(&self, a: DVec3, b: DVec3) -> f64 {
        let [s, h] = self.wide.map(|w| w.value().max(1e-3));
        let squeeze = DVec3::new(1.0 / s, 1.0 / h, 1.0 / s);
        let (from, way) = ((a - self.at) * squeeze, (b - a) * squeeze);
        let (long, length) = (way.length(), (b - a).length());
        if long < 1e-12 {
            return 0.0;
        }
        let near = -from.dot(way) / long;
        let off = (from.length_squared() - near * near).max(0.0);
        let root2 = core::f64::consts::SQRT_2;
        let share = 0.5 * (libm::erf((long - near) / root2) + libm::erf(near / root2));
        let tau = core::f64::consts::TAU;
        self.mass.value() * det::exp(-0.5 * off) * share * length / long / (tau * s * s * h)
    }
}

#[cfg(test)]
mod tests;
