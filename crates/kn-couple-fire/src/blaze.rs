//! Fire that is fed and that spreads (`damage-wear-impacts.md` §7): the puddles a leak makes, the tyres, guards and tanks
//! round them and battery packs, each burning by its own law (`kn-fire`) in one wind. Each step every flame stands where its
//! fire is and leans with the wind; what falls on everything else warms it, and what is hot enough and has a flame at it
//! lights. So a leak under a truck lights the tyre downwind of it and not the one upwind.
//!
//! A puddle lights from a flame that reaches it, from a hot surface over it, or, if its vapour lights cold as petrol's does,
//! from a flame a little way off; from the spark of a live wire that touches and lets go ([`parting`]). Water played on it ([`Hosed`]) cools
//! what it lands on: what of it goes out goes by what burns there ([`kn_fire::Water`]). Nothing here moves: whoever owns the bodies sets each place.

use core::f64::consts::PI;

use kn_fire::room::AIR_OXYGEN;
use kn_fire::{Solid, Source, Spill, Venting, Water, ignites};
use kn_math::{DVec3, det};
use kn_storage::lithium::reactions;
use kn_storage::pack::Pack;
use kn_units::{
    Amps, Henries, Joules, Kelvin, Kilograms, KilogramsPerSecond, KilogramsPerSquareMeterSecond, MetersPerSecond,
    Seconds, Watts,
};

use crate::flame::{Flame, engulfed};

/// How far off a flame still touches what it plays on, m (estimate: a flame flickers).
const PLAYS: f64 = 0.15;
/// How far a cold liquid's vapour carries a flame back to it, m (estimate, for petrol's in little wind).
const VAPOUR: f64 = 1.0;
/// How far off a flame lights the gas a pack vents, m (estimate: a jet some metres long).
const VENTS: f64 = 2.0;
/// What a burning thing's own flame puts back on it, W/m² (estimate, a cone calorimeter's range of 20 to 40 kW/m²).
const OWN: f64 = 25e3;
/// How much of a runaway cell's reactants is used up when its vent has let its gas go (estimate).
const GONE: f64 = 0.5;

/// What a pack's case lets through, W/(m²·K) (estimate: a couple of millimetres of plastic or steel and the air behind it).
const SHELL: f64 = 40.0;
/// The Stefan–Boltzmann constant, W/(m²·K⁴).
const SIGMA: f64 = 5.670_374e-8;

/// A spill on the ground.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Puddle {
    /// Its middle, world.
    pub at: DVec3,
    /// What lies there.
    pub spill: Spill,
    /// What runs into it.
    pub leak: KilogramsPerSecond,
    /// How fast the ground drinks it.
    pub soaks: MetersPerSecond,
    /// The hottest surface over it, a manifold it drips on.
    pub surface: Kelvin,
    /// Whether it burns.
    pub burning: bool,
    /// How much of it foam covers, 0 to 1.
    pub foam: f64,
}

impl Puddle {
    /// `spill` at `at`, unlit, on ground that drinks nothing.
    #[must_use]
    pub const fn new(at: DVec3, spill: Spill) -> Self {
        Self {
            at,
            spill,
            leak: KilogramsPerSecond::new(0.0),
            soaks: MetersPerSecond::new(0.0),
            surface: Kelvin::STANDARD_AMBIENT,
            burning: false,
            foam: 0.0,
        }
    }

    fn radius(&self) -> f64 {
        det::sqrt(self.spill.area().value() / PI)
    }
}

/// A solid thing that can burn.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Burning {
    /// Its middle, world.
    pub at: DVec3,
    /// It.
    pub solid: Solid,
    /// What falls on it now, W/m².
    pub flux: f64,
}

impl Burning {
    /// `solid` at `at`.
    #[must_use]
    pub const fn new(at: DVec3, solid: Solid) -> Self {
        Self { at, solid, flux: 0.0 }
    }
}

/// A battery pack and the gas its runaway cells vent.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PackFire {
    /// Its middle, world.
    pub at: DVec3,
    /// Its case's face, m².
    pub face: f64,
    /// What that case lets through to the cells, W/(m²·K).
    pub shell: f64,
    /// How wide the opening its gas comes out of is, m.
    pub opening: f64,
    /// What its cells vent.
    pub venting: Venting,
    /// Which cells have gone.
    gone: Vec<bool>,
    /// The gas it let out unburnt.
    pub gas: Kilograms,
}

impl PackFire {
    /// A pack at `at` with a case of `face` m² that vents through an `opening` that wide.
    #[must_use]
    pub const fn new(at: DVec3, face: f64, opening: f64) -> Self {
        Self { at, face, shell: SHELL, opening, venting: Venting::EMPTY, gone: Vec::new(), gas: Kilograms::new(0.0) }
    }

    /// The heat its case, glowing at what `falls` on it (W/m²) keeps it at, lets through to cells at `cells` K, W.
    fn lets(&self, falls: f64, air: f64, cells: f64) -> f64 {
        let fourth = |t: f64| t * t * t * t;
        let case = det::sqrt(det::sqrt(falls.max(0.0) / SIGMA + fourth(air)));
        if falls > 0.0 { self.shell * self.face * (case - cells) } else { 0.0 }
    }

    /// How many of its cells have run away.
    #[must_use]
    pub fn gone(&self) -> usize {
        self.gone.iter().filter(|g| **g).count()
    }

    /// Takes in what `pack`'s cells have run away since the last step, and its hottest cell's temperature.
    fn watch(&mut self, pack: &Pack) -> Kelvin {
        let spec = pack.spec();
        self.gone.resize(pack.cells().len(), false);
        let hours = spec.capacity.to_amp_hours();
        for (gone, left) in self.gone.iter_mut().zip(pack.reactants()) {
            if !*gone && left.spent(reactions(spec.chemistry)) > GONE {
                *gone = true;
                self.venting.take(hours * spec.ocv.full(), left.burnt());
            }
        }
        let hottest = pack.temperatures().iter().copied().fold(0.0, f64::max);
        Kelvin::new(hottest).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }
}

/// The spark as a circuit that carries `current` in a loop of `inductance` parts over a liquid at `fuel`: what its magnetic field held,
/// `½ L I²`, all of it in the gap. A chafed battery lead gives a thousand times what lights a vapour.
#[must_use]
pub fn parting(current: Amps, inductance: Henries, fuel: Kelvin) -> Source {
    let i = current.value();
    Source::Spark { energy: Joules::new(0.5 * inductance.value() * i * i), fuel }
}

/// Water played on a fire.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hosed {
    /// Where it lands, and how far round that, m.
    pub at: (DVec3, f64),
    /// What lands.
    pub water: Water,
}

/// What burns in one place, and the air it burns in.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Blaze {
    /// The spills.
    pub puddles: Vec<Puddle>,
    /// The solid things.
    pub things: Vec<Burning>,
    /// The packs.
    pub packs: Vec<PackFire>,
    /// The wind.
    pub wind: DVec3,
    /// The air's temperature.
    pub air: Kelvin,
    /// The air's oxygen, a share, and the share of its free rate a fire burns at in it.
    pub oxygen: (f64, f64),
    /// Flames that stand round it and are not its own, a burning field's.
    #[serde(skip)]
    pub round: Vec<Flame>,
    /// Water played on it now.
    #[serde(default)]
    pub hosed: Option<Hosed>,
    /// Each fire's heat over the last step, W: the puddles', the things', the packs'.
    heats: Vec<f64>,
}

impl Default for Blaze {
    fn default() -> Self {
        Self {
            puddles: Vec::new(),
            things: Vec::new(),
            packs: Vec::new(),
            wind: DVec3::ZERO,
            air: Kelvin::STANDARD_AMBIENT,
            oxygen: (AIR_OXYGEN, 1.0),
            round: Vec::new(),
            hosed: None,
            heats: Vec::new(),
        }
    }
}

impl Blaze {
    /// Nothing burning yet, in `wind`.
    #[must_use]
    pub fn windy(wind: DVec3) -> Self {
        Self { wind, ..Self::default() }
    }

    /// The heat all of it gives.
    #[must_use]
    pub fn heat(&self) -> Watts {
        Watts::new(self.heats.iter().sum())
    }

    /// The flames standing now, each with its fire's place in the row of puddles, things and packs.
    pub fn flames(&self) -> impl Iterator<Item = (usize, Flame)> + '_ {
        let puddles = self.puddles.iter().map(|p| (p.at, 2.0 * p.radius()));
        let things = self.things.iter().map(|t| (t.at, det::sqrt(4.0 * t.solid.alight().value() / PI)));
        let packs = self.packs.iter().map(|p| (p.at, p.opening));
        let places = puddles.chain(things).chain(packs);
        let lit = |(k, ((at, wide), heat)): (usize, ((DVec3, f64), &f64))| {
            (*heat > 0.0).then(|| (k, Flame::new(at, Watts::new(*heat), wide, self.wind)))
        };
        places.zip(&self.heats).enumerate().filter_map(lit)
    }

    /// The heat falling on a thing at `p` from every flame, those round it too, W/m².
    #[must_use]
    pub fn flux(&self, p: DVec3) -> f64 {
        let flames = self.flames().map(|(_, f)| f).chain(self.round.iter().copied());
        flames.map(|f| f.flux(p)).fold(0.0, |all, one| all + one).min(engulfed())
    }

    /// The hottest gas at `p` of any flame's.
    #[must_use]
    pub fn gas(&self, p: DVec3) -> Kelvin {
        let round = self.round.iter().map(|f| f.gas(p).value());
        let hottest = self.flames().map(|(_, f)| f.gas(p).value()).chain(round).fold(self.air.value(), f64::max);
        Kelvin::new(hottest).unwrap_or(self.air)
    }

    /// The water that lands at `p`.
    fn lands(&self, p: DVec3) -> Option<Water> {
        self.hosed.filter(|h| (h.at.0 - p).with_y(0.0).length() <= h.at.1).map(|h| h.water)
    }

    /// Offers `source` to every puddle within `reach` metres of `at`: whether one lit.
    pub fn offer(&mut self, source: Source, at: DVec3, reach: f64) -> bool {
        let oxygen = self.oxygen.0;
        let mut lit = false;
        for p in &mut self.puddles {
            let near = p.spill.mass.value() > 0.0 && (p.at - at).length() <= p.radius() + reach;
            if near && !p.burning && p.foam < 1.0 && ignites(&p.spill.fuel, source, oxygen) {
                p.burning = true;
                lit = true;
            }
        }
        lit
    }

    /// One step of `dt`, with the packs its [`PackFire`]s watch in their order.
    pub fn step(&mut self, packs: &mut [Pack], dt: Seconds) {
        let round = self.round.iter().map(|f| (usize::MAX, *f));
        let flames: Vec<(usize, Flame)> = self.flames().chain(round).collect();
        let (share, factor) = self.oxygen;
        let (n, m) = (self.puddles.len(), self.things.len());
        self.heats.clear();
        let wet: Vec<Option<Water>> = (self.puddles.iter().map(|p| p.at))
            .chain(self.things.iter().map(|t| t.at))
            .chain(self.packs.iter().map(|p| p.at))
            .map(|at| self.lands(at))
            .collect();
        let water = |k: usize| wet.get(k).copied().flatten();
        for (k, p) in self.puddles.iter_mut().enumerate() {
            let radius = p.radius();
            let near = |f: &Flame| {
                let to = f.base - p.at;
                let edge = p.at + to.normalize_or_zero() * radius.min(to.length());
                let vapour = if p.spill.fuel.flash_point < self.air { VAPOUR } else { PLAYS };
                f.touches(edge, vapour)
            };
            let lies = p.spill.mass.value() > 1e-6;
            let reached = flames.iter().any(|(j, f)| *j != k && near(f));
            let hot = ignites(&p.spill.fuel, Source::Dripping(p.surface), share);
            let under = water(k).map_or(1.0, |w| w.leaves(&p.spill.fuel, self.air));
            if let Some(w) = water(k).filter(|w| !w.fog) {
                p.spill.floats(w.rate, dt);
            } else {
                p.spill.floats(KilogramsPerSquareMeterSecond::ZERO, dt);
            }
            if !lies || p.foam >= 1.0 || factor <= 0.0 || under <= 0.0 {
                p.burning = false;
            } else if (reached || hot) && share >= kn_fire::room::LIMITING_OXYGEN {
                p.burning = true;
            }
            let burns = if p.burning { factor * under * (1.0 - p.foam.clamp(0.0, 1.0)) } else { 0.0 };
            self.heats.push(p.spill.step(p.leak, burns, p.soaks, dt).value());
        }
        for (k, t) in self.things.iter_mut().enumerate() {
            let others = || flames.iter().filter(|(j, _)| *j != n + k);
            let own = if t.solid.burns() { OWN } else { 0.0 };
            t.flux = others().map(|(_, f)| f.flux(t.at)).sum::<f64>().min(engulfed()) + own;
            let pilot = others().any(|(_, f)| f.touches(t.at, PLAYS));
            if let Some(w) = water(n + k) {
                t.solid.cool(w.cools(t.solid.face.value()), self.air, dt);
                if w.puts_out(t.flux - own) {
                    t.solid.quench();
                }
            }
            self.heats.push(t.solid.step(t.flux, pilot, (self.air, factor), dt).value());
        }
        for (k, (p, pack)) in self.packs.iter_mut().zip(packs).enumerate() {
            let others = || flames.iter().filter(|(j, _)| *j != n + m + k);
            let hottest = p.watch(pack);
            let own = if p.venting.burning { OWN } else { 0.0 };
            let falls = others().map(|(_, f)| f.flux(p.at)).sum::<f64>().min(engulfed()) + own;
            let cells = mean(pack.temperatures());
            // Water keeps its case at the air's own temperature, whatever falls on it.
            let through = match water(n + m + k) {
                Some(w) if w.takes() > falls => p.shell * p.face * (self.air.value() - cells),
                _ => p.lets(falls, self.air.value(), cells),
            };
            pack.set_outside(Watts::new(through));
            let pilot = others().any(|(_, f)| f.touches(p.at, VENTS));
            let out = p.venting.step(hottest, pilot, share, dt);
            p.gas += out.gas;
            self.heats.push(out.heat.value());
        }
    }
}

/// The mean of `xs`.
fn mean(xs: &[f64]) -> f64 {
    xs.iter().sum::<f64>() / f64::from(u32::try_from(xs.len().max(1)).unwrap_or(u32::MAX))
}

#[cfg(test)]
mod tests;
