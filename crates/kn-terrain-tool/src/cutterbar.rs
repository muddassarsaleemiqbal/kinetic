//! A disc mower's cutter bar (`docs/catalogue/farm.md`, `cutterbar_rotary`): a row of discs with two knives swinging on each, which cut by speed alone.
//!
//! - **They cut by impact.** Nothing holds a stem but its own weight and stiffness, so a slow knife pushes it over: under 20 m/s it cuts little, and at 35 all of what it meets (Tuck, O'Dogherty, Baker
//!   and Gale, *J. Agric. Eng. Res.* 50, 1991, found 25 to 35 m/s critical). A disc's knives go at 80.
//! - **Each takes a bite** as deep as the bar goes on between one knife and the next, `v / (n z)`. A bite deeper than the knife is long leaves the rest standing, in strips: what a slow
//!   PTO, a quick tractor or a lost knife does.
//! - **Its power** goes three ways. Its discs and gears churn air and oil at the cube of their speed. Its edges sever stems at 82 mJ for each square millimetre of them, and at 155 once blunt
//!   (O'Dogherty and Gale, *J. Agric. Eng. Res.* 33, 1986). And most goes into throwing what it has cut, `½ ṁ (k v)²`.
//! - **A stone** that a knife meets breaks it off if the blow has more in it than the knife's steel takes, else nicks it. One that stands higher than the disc's edge stops the disc, and its hub
//!   shears before the gears do.

use core::f64::consts::PI;

use kn_units::{Kilograms, KilogramsPerSquareMeter, Meters, MetersPerSecond, Newtons, RadiansPerSecond, Watts};

/// The speeds between which a knife comes to cut all it meets, m/s.
const CRITICAL: [f64; 2] = [20.0, 35.0];
/// What it takes to sever a square metre of stems' section, J, sharp and blunt.
const SEVERS: [f64; 2] = [82e3, 155e3];
/// How much of the knives' speed the crop leaves with (an estimate that gives a 3.2 m bar its makers' 40 kW).
const THROWN: f64 = 0.55;
/// What a disc and its gears churn at 3,000 rpm, W (an estimate: a quarter of a bar's power is taken with nothing to cut).
const CHURNS: f64 = 1_200.0;
const RATED: f64 = 100.0 * PI;
/// A stone's density, kg/m³.
const STONE: f64 = 2_650.0;

/// A cutter bar's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CutterbarSpec {
    /// Its discs, and how far apart.
    pub discs: usize,
    /// See `discs`.
    pub pitch: Meters,
    /// Its knives' tips from their disc's middle, and how much of a knife stands out past the disc's edge.
    pub reach: Meters,
    /// See `reach`.
    pub blade: Meters,
    /// A knife's mass, and what breaking it takes, J.
    pub knife: Kilograms,
    /// See `knife`.
    pub tough: f64,
    /// How high it cuts, and how high its discs' edges are.
    pub height: Meters,
}

impl CutterbarSpec {
    /// The catalogue's 3.2 m bar: eight discs, their knives 96 × 48 × 4 mm of boron steel, which takes some 40 J a square centimetre broken across (an estimate of its Charpy energy at 48 HRC).
    #[must_use]
    pub const fn standard() -> Self {
        Self {
            discs: 8,
            pitch: Meters::new(0.40),
            reach: Meters::new(0.265),
            blade: Meters::new(0.048),
            knife: Kilograms::new(0.12),
            tough: 77.0,
            height: Meters::new(0.05),
        }
    }

    /// How wide it cuts.
    #[must_use]
    pub fn width(&self) -> Meters {
        Meters::new((0..self.discs).map(|_| self.pitch.value()).sum())
    }

    /// How fast its knives' tips go with its discs at `turns`.
    #[must_use]
    pub fn tips(&self, turns: RadiansPerSecond) -> MetersPerSecond {
        MetersPerSecond::new(turns.value().abs() * self.reach.value())
    }
}

/// A stand of grass.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sward {
    /// What stands on a square metre, fresh.
    pub mass: KilogramsPerSquareMeter,
    /// Its stems' own section on a square metre of ground, m².
    pub stems: f64,
}

impl Sward {
    /// A first cut of 25 t of fresh grass a hectare, 700 stems of 2 mm² to the square metre.
    pub const FIRST_CUT: Self = Self { mass: KilogramsPerSquareMeter::new(2.5), stems: 1.4e-3 };
}

/// What a disc and a stone did to each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Struck {
    /// The knife is nicked.
    Nicked,
    /// It has broken off.
    Broken,
    /// The disc's hub has sheared.
    Sheared,
}

/// One of its discs.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CutterDisc {
    /// How many of its knives are gone, of two.
    pub lost: u8,
    /// How blunt the others are, 0 to 1.
    pub blunt: f64,
    /// Whether its hub has sheared: it stands still.
    pub sheared: bool,
}

/// A cutter bar.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cutterbar {
    spec: CutterbarSpec,
    discs: Vec<CutterDisc>,
}

impl Cutterbar {
    /// One with sharp knives.
    #[must_use]
    pub fn new(spec: CutterbarSpec) -> Self {
        Self { discs: vec![CutterDisc::default(); spec.discs], spec }
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &CutterbarSpec {
        &self.spec
    }

    /// Its discs.
    #[must_use]
    pub fn discs(&self) -> &[CutterDisc] {
        &self.discs
    }

    /// The share of what disc `n` goes over that it leaves standing, the bar going `ahead` and its discs at `turns`.
    #[must_use]
    pub fn leaves(&self, n: usize, ahead: MetersPerSecond, turns: RadiansPerSecond) -> f64 {
        let Some(disc) = self.discs.get(n).filter(|d| !d.sheared && d.lost < 2) else { return 1.0 };
        let [from, all] = CRITICAL;
        let x = ((self.spec.tips(turns).value() - from) / (all - from)).clamp(0.0, 1.0);
        let cuts = x * x * (3.0 - 2.0 * x);
        let knives = f64::from(2 - disc.lost);
        let bite = 2.0 * PI * ahead.value().abs() / (turns.value().abs() * knives).max(1e-9);
        1.0 - cuts * (self.spec.blade.value() / bite.max(1e-9)).min(1.0)
    }

    /// The power it takes in `sward`: what it churns, what it severs with and what it throws with.
    #[must_use]
    pub fn takes(&self, sward: &Sward, ahead: MetersPerSecond, turns: RadiansPerSecond) -> [Watts; 3] {
        let mut out = [0.0; 3];
        let tips = self.spec.tips(turns).value();
        for (n, disc) in self.discs.iter().enumerate().filter(|(_, d)| !d.sheared) {
            let x = turns.value().abs() / RATED;
            let over = self.spec.pitch.value() * ahead.value().abs() * (1.0 - self.leaves(n, ahead, turns));
            let [sharp, blunt] = SEVERS;
            let severs = sharp + (blunt - sharp) * disc.blunt;
            let thrown = 0.5 * sward.mass.value() * THROWN * THROWN * tips * tips;
            for (sum, add) in out.iter_mut().zip([CHURNS * x * x * x, over * sward.stems * severs, over * thrown]) {
                *sum += add;
            }
        }
        out.map(Watts::new)
    }

    /// How hard its discs shake it, each that has lost one knife of its two by the other's pull, `m r ω²`.
    #[must_use]
    pub fn shakes(&self, turns: RadiansPerSecond) -> Newtons {
        // A knife is twice as long as stands out: its middle runs at the disc's edge.
        let arm = self.spec.reach.value() - self.spec.blade.value();
        let one = self.spec.knife.value() * arm * turns.value() * turns.value();
        Newtons::new(self.discs.iter().filter(|d| !d.sheared && d.lost == 1).map(|_| one).sum())
    }

    /// Dulls its knives by what `area`, m², of grass did to each: a hectare or two a disc takes the edge off (an estimate).
    pub fn wear(&mut self, area: f64) {
        for disc in self.discs.iter_mut().filter(|d| !d.sheared) {
            disc.blunt = (disc.blunt + area / 1.5e4).min(1.0);
        }
    }

    /// Disc `n` meets a stone `across`, lying on the ground: what comes of it. None for one it goes over, or a disc that has nothing to meet it with.
    pub fn strike(&mut self, n: usize, across: Meters, turns: RadiansPerSecond) -> Option<Struck> {
        let (spec, tips) = (self.spec, self.spec.tips(turns).value());
        let disc = self.discs.get_mut(n).filter(|d| !d.sheared)?;
        let high = across.value() - spec.height.value();
        if high <= 0.0 || tips <= 0.0 {
            return None;
        }
        // Its discs' edges run a knife's thickness and a hand's play over its knives: a stone as high as that is met by the disc itself.
        if high > 0.02 {
            disc.sheared = true;
            return Some(Struck::Sheared);
        }
        if disc.lost > 1 {
            return None;
        }
        let stone = STONE * PI / 6.0 * across.value() * across.value() * across.value();
        let knife = spec.knife.value();
        let blow = 0.5 * knife * stone / (knife + stone) * tips * tips;
        // A stone half buried is met by its top alone, by so much of its breadth as stands in the knife's way.
        let square = (high / 0.02).min(1.0);
        if blow * square > spec.tough {
            disc.lost += 1;
            return Some(Struck::Broken);
        }
        disc.blunt = (disc.blunt + 0.1).min(1.0);
        Some(Struck::Nicked)
    }

    /// Fits new knives, and hubs where they have sheared.
    pub fn mend(&mut self) {
        self.discs.fill(CutterDisc::default());
    }
}

#[cfg(test)]
mod tests;
