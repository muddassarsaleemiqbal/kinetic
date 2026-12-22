//! A rope that wears where it runs over its sheaves, parts, and whips back.
//!
//! - **It tires by bending.** Every piece of a wire rope that runs onto a sheave and off it again is bent once. How many times it stands that is Feyrer's
//!   (*Wire Ropes*, 2nd ed., Springer 2015, eq. 3.55), for a rope `d` across over a sheave `D` at a tension `S`:
//!
//!   `lg N = a₀ + (a₁ + a₃ lg D/d) (lg S/d² − 0.4 lg R₀/1770) + a₂ lg D/d + lg f_d + lg f_L`,
//!
//!   so a sheave of 15 diameters in place of 25 costs it three quarters of its life. Its bends are kept by its pieces, half a metre each, counted from its end: a hoist worn over
//!   one stretch is cut and turned about, as in a yard.
//! - **It parts** where a span pulls harder than what is left of it bears.
//! - **It whips back.** A stretched rope let go flies at `v = T / √(E A m')`, the speed at which all it held as a spring is its own motion (`½ T² L / E A` = `½ m' L v²`). Wire comes
//!   back at some 50 m/s; nylon, which stretches by a third before it goes, at over 200, though half its work is lost as heat in it: the 800 km/h that mooring crews
//!   are warned of (West of England P&I, *Snap back zones*). Each end flies for what holds it, and as far past.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, RopeId, Shape, World};
use kn_units::{Joules, Kilograms, KilogramsPerMeter, Meters, MetersPerSecond, Newtons};

/// A rope's pieces, m, and the most it keeps.
const PIECE: f64 = 0.5;
const PIECES: usize = 4_000;
/// How steeply it weakens as its bends run out: a tenth gone at three fifths of them, where its broken wires would have it taken off (an estimate).
const WEAKENS: f64 = 4.0;
/// A whipping end's body: this much of the rope, m, at the least and at the most, that comes round as one.
const END: (f64, f64) = (0.3, 2.0);

/// Feyrer's constants for a wire rope's kind.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bends {
    /// `a₀` to `a₃`.
    pub a: [f64; 4],
    /// Its wires' nominal strength, N/mm².
    pub wires: f64,
}

/// What a rope is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Make {
    /// Its diameter.
    pub diameter: Meters,
    /// What it breaks at new.
    pub breaks: Newtons,
    /// Its pull for its whole length again of stretch.
    pub stiffness: Newtons,
    /// Its mass a metre.
    pub mass: KilogramsPerMeter,
    /// The share of the work of stretching it that it gives back.
    pub springs: f64,
    /// How it tires, a wire rope.
    pub bends: Option<Bends>,
}

impl Make {
    /// A Warrington-Seale rope of eight strands round a steel core, 1,770 N/mm², as cranes and winches run: `0.63 d²` kN (EN 12385-4's minimum breaking force factor,
    /// 0.356 of the wires' strength), 0.40 kg a metre for 10 mm, and 105 kN/mm² over a metallic area of 0.49 of its circle.
    #[must_use]
    pub fn wire(diameter: Meters) -> Self {
        let mm = diameter.value() * 1e3;
        Self {
            diameter,
            breaks: Newtons::new(0.356 * 1770.0 * mm * mm),
            stiffness: Newtons::new(105e3 * 0.49 * core::f64::consts::FRAC_PI_4 * mm * mm),
            mass: KilogramsPerMeter::new(0.0040 * mm * mm),
            springs: 0.95,
            bends: Some(Bends { a: [1.278, 0.029, 6.241, -1.613], wires: 1770.0 }),
        }
    }

    /// A laid nylon rope: `0.21 d²` kN, 0.62 kg a metre for 32 mm, a third longer as it breaks, and giving back half (typical makers' figures).
    #[must_use]
    pub fn nylon(diameter: Meters) -> Self {
        let mm = diameter.value() * 1e3;
        let breaks = 210.0 * mm * mm;
        Self {
            diameter,
            breaks: Newtons::new(breaks),
            stiffness: Newtons::new(breaks / 0.35),
            mass: KilogramsPerMeter::new(0.000_61 * mm * mm),
            springs: 0.5,
            bends: None,
        }
    }

    /// How many bends over a sheave whose rope lies `over` across it stands at `pull`, each reaching `long` of it.
    #[must_use]
    pub fn endures(&self, over: Meters, pull: Newtons, long: Meters) -> f64 {
        let Some(Bends { a: [a0, a1, a2, a3], wires }) = self.bends else { return f64::INFINITY };
        let lg = |x: f64| det::ln(x) / core::f64::consts::LN_10;
        let mm = self.diameter.value() * 1e3;
        let wide = lg(over.value() / self.diameter.value());
        let stress = lg((pull.value() / (mm * mm)).max(1.0)) - 0.4 * lg(wires / 1770.0);
        let size = 0.52 / (det::pow(mm.max(6.0) / 16.0, 0.3) - 0.48);
        let length = 1.54 / (2.54 - det::pow((long / self.diameter).max(10.0) / 57.5, -0.14));
        let lives = a0 + (a1 + a3 * wide) * stress + a2 * wide + lg(size) + lg(length);
        det::pow(10.0, lives)
    }

    /// How fast it flies let go at `pull`.
    #[must_use]
    pub fn whips(&self, pull: Newtons) -> MetersPerSecond {
        MetersPerSecond::new(pull.value() * det::sqrt(self.springs / (self.stiffness.value() * self.mass.value())))
    }
}

/// A rope that has just parted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Parted {
    /// Where, the middle of the span that went.
    pub at: DVec3,
    /// The pull it went at.
    pub pull: Newtons,
    /// How fast its ends fly.
    pub speed: MetersPerSecond,
    /// The work they fly with.
    pub work: Joules,
    /// The two ends, as bodies in the world now.
    pub ends: [Option<BodyId>; 2],
}

/// A rope in the world with its wear.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cable {
    /// The rope.
    pub rope: RopeId,
    /// What it is.
    pub make: Make,
    /// How far across the rope lies over each of its sheaves, `D`, from its start.
    pub sheaves: Vec<Meters>,
    /// The share of its bends each piece has used, from its end.
    used: Vec<f64>,
    /// Which piece lay on each sheave last.
    on: Vec<Option<usize>>,
    parted: bool,
}

impl Cable {
    /// A new rope of `make`, over sheaves on which it lies `sheaves` across.
    #[must_use]
    pub fn new(rope: RopeId, make: Make, sheaves: Vec<Meters>) -> Self {
        let on = vec![None; sheaves.len()];
        Self { rope, make, sheaves, used: Vec::new(), on, parted: false }
    }

    /// The share of its bends its worst piece has used, and whether it has parted.
    #[must_use]
    pub fn worn(&self) -> (f64, bool) {
        (self.used.iter().copied().fold(0.0, f64::max), self.parted)
    }

    /// What is left of its strength where it has bent the most.
    #[must_use]
    pub fn bears(&self) -> Newtons {
        let (used, _) = self.worn();
        self.make.breaks * (1.0 - det::pow(used.min(1.0), WEAKENS))
    }

    /// Puts `share` of its bends behind every piece of it: a rope that has done that much work.
    pub fn age(&mut self, world: &World, share: f64) {
        let long = world.rope_length(self.rope).map_or(0.0, Meters::value);
        let n = piece(long) + 1;
        self.used.resize(self.used.len().max(n), 0.0);
        self.used.iter_mut().for_each(|u| *u += share);
    }

    /// Takes `share` of the bends that are left to the piece `from_end` of the rope from its end: crushed on its drum, or drawn into a kink.
    pub fn hurt(&mut self, from_end: Meters, share: f64) {
        let at = piece(from_end.value());
        self.used.resize(self.used.len().max(at + 1), 0.0);
        if let Some(used) = self.used.get_mut(at) {
            *used += det::max(1.0 - *used, 0.0) * share;
        }
    }

    /// After a step of the world: bends what has run over its sheaves, and parts it if a span pulls harder than it bears. The ends of a parted rope are two bodies
    /// of it, flying.
    pub fn step(&mut self, world: &mut World) -> Option<Parted> {
        if self.parted {
            return None;
        }
        self.bend(world);
        let spans = 0..world.rope_spans(self.rope);
        let tight = spans.filter_map(|s| Some((world.rope_tension(self.rope, s)?, s)));
        let (pull, span) = tight.max_by(|a, b| a.0.value().total_cmp(&b.0.value()))?;
        if pull.value() <= self.bears().value() {
            return None;
        }
        let (from, to) = world.rope_span(self.rope, span)?;
        world.part_rope(self.rope);
        self.parted = true;
        let speed = self.make.whips(pull);
        let long = (to - from).length();
        let work = 0.5 * self.make.mass.value() * long * speed.value() * speed.value();
        let at = (from + to) * 0.5;
        let ends = [from, to].map(|holds| self.end(world, at, holds, speed));
        Some(Parted { at, pull, speed, work: Joules::new(work), ends })
    }

    /// The end that flies from `at` for what still holds it.
    fn end(&self, world: &mut World, at: DVec3, holds: DVec3, speed: MetersPerSecond) -> Option<BodyId> {
        let run = holds - at;
        let along = run.normalize_or_zero();
        let (least, most) = END;
        let long = (0.5 * run.length()).clamp(least, most);
        let turn = DQuat::from_rotation_arc(DVec3::X, along);
        let radius = self.make.diameter * 0.5;
        let shape = Shape::Cylinder { half_length: Meters::new(0.5 * long), radius };
        let density = Kilograms::new(self.make.mass.value() * long) / shape.volume();
        let of = Material { density, ..Material::STEEL };
        let pose = Pose::new(at + along * (0.5 * long + 0.02), turn);
        let end = BodyDesc { velocity: along * speed.value(), ..BodyDesc::dynamic(shape, of, pose) };
        world.add_body(&end).ok()
    }

    /// Counts each piece that has come onto a sheave or gone off it since the last step as bent once.
    fn bend(&mut self, world: &World) {
        // The rope from its end to each sheave, the last one first.
        let whole = world.rope_length(self.rope).unwrap_or(self.make.diameter);
        let mut out = 0.0;
        for (i, (over, last)) in self.sheaves.iter().zip(&mut self.on).enumerate().rev() {
            let (Some(long), Some(pull)) = (world.rope_free_length(self.rope, i + 1), world.rope_tension(self.rope, i))
            else {
                continue;
            };
            out += long.value();
            let now = piece(out);
            if let Some(was) = last.replace(now).filter(|&was| was != now) {
                let bend = 1.0 / self.make.endures(*over, pull, whole);
                let (from, to) = (was.min(now), was.max(now));
                self.used.resize(self.used.len().max(to), 0.0);
                self.used.iter_mut().take(to).skip(from).for_each(|u| *u += bend);
            }
        }
    }
}

/// The piece `long` metres from the end.
fn piece(long: f64) -> usize {
    (1..PIECES).find(|&n| f64::from(u32::try_from(n).unwrap_or(u32::MAX)) * PIECE > long).unwrap_or(PIECES) - 1
}

#[cfg(test)]
mod tests;
