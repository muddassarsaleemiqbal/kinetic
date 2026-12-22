//! Squat: a hull under way in shallow water is drawn down onto the bed (§4.2, item 3).
//!
//! In water shallow against its length a hull's displacement flows past it in plan, spread evenly over the depth `h`, so
//! each section is a source of strength `U S'(x) / h` (Tuck, "Shallow-water flows past slender bodies", *Journal of
//! Fluid Mechanics* 26, 1966). Below the critical speed `√(g h)`, `F = U / √(g h) < 1`, the water beside a section runs
//! faster by
//!
//! `u(x) = U / (2π h √(1 − F²)) ⨍ S'(ξ) / (x − ξ) dξ`,
//!
//! and by Bernoulli the pressure falls by `ρ U u`: over the beam `B(x)` it takes `ρ U u B` of lift from each metre. A
//! full bow draws the bow down more. Past the critical speed the flow is a supersonic wing's, `u = −U S'_s / (2 h √(F² −
//! 1))` with `S'_s` the section's growth from the bow aft: the bow is raised and the hull hardly sinks. Both grow without
//! end at the critical speed itself, where the theory fails; `|1 − F²|` is held to at least a tenth and the two are blended
//! across it.
//!
//! What the bed adds to the resistance is Lackenby's speed loss (Lackenby, "The effect of shallow water on ship speed",
//! *Shipbuilder and Marine Engine-Builder* 70, 1963): a hull of midship section `A_M` needs at `V` what it would need in
//! deep water at `V / (1 − δ)`, `δ = 0.1242 (A_M / h² − 0.05) + 1 − √tanh(g h / V²)`.

#[cfg(test)]
mod tests;

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, SquareMeters};

use crate::strip::{Section, spaced};
use crate::{HydroMesh, Water};

/// The sections a hull is cut at.
const STATIONS: u32 = 20;
/// The least `|1 − F²|` the theory is read at, and half the width of `F²` over which its two sides are blended.
const NEAR: f64 = 0.1;
/// The most of its speed a hull loses to the bed by Lackenby's formula, whose trials went no further.
const MOST: f64 = 0.5;

/// What a hull's own sections make of shallow water: its lift and its moment about its origin, bow (`+x`) up, over
/// `ρ U² / (h √|1 − F²|)`.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Squat {
    /// Below the critical speed, m³ and m⁴: taken away.
    below: [f64; 2],
    /// Above it, moving ahead: given.
    above: [f64; 2],
}

impl Squat {
    /// The squat of `shell`, upright and floating with its waterline at height `level` in its own axes.
    #[must_use]
    pub fn of(shell: &HydroMesh, level: Meters) -> Self {
        let sections: Vec<(f64, f64, f64)> = spaced(shell, STATIONS)
            .map(|(x, _)| {
                let cut = Section::cut(shell, x, level.value());
                (x, cut.beam, cut.area)
            })
            .collect();
        let (Some(first), Some(last)) = (sections.first(), sections.last()) else { return Self::default() };
        // The ends, half a station beyond the first and the last, displace nothing.
        let half = 0.5 * (last.0 - first.0) / f64::from(STATIONS - 1);
        let ends = [(first.0 - half, first.1, 0.0), (last.0 + half, last.1, 0.0)];
        Self::from_sections(&[&ends[..1], &sections, &ends[1..]].concat())
    }

    /// The squat of a hull whose sections along `x`, stern first, are `(x, beam, area)`, straight between them.
    fn from_sections(sections: &[(f64, f64, f64)]) -> Self {
        let spans = || sections.iter().zip(sections.iter().skip(1)).filter(|(a, b)| b.0 > a.0);
        let mut out = Self::default();
        for (a, b) in spans() {
            let (x, width, beam) = (0.5 * (a.0 + b.0), b.0 - a.0, 0.5 * (a.1 + b.1));
            // Each span's sections grow evenly, so its share of the integral is a logarithm; its own is nothing.
            let drawn: f64 =
                spans().map(|(c, d)| (d.2 - c.2) / (d.0 - c.0) * det::ln(((x - c.0) / (x - d.0)).abs())).sum();
            let pull = drawn * beam * width / (2.0 * PI);
            let push = -0.5 * (b.2 - a.2) * beam;
            out.below = [out.below[0] + pull, out.below[1] + pull * x];
            out.above = [out.above[0] + push, out.above[1] + push * x];
        }
        out
    }

    /// The lift, N, and the moment about its origin, N·m, bow up, on the hull at `speed` along its `x` over `water` that
    /// is `depth` deep: mostly a pull down.
    #[must_use]
    pub fn load(&self, water: &Water, depth: Meters, speed: MetersPerSecond) -> [f64; 2] {
        let (u, h) = (speed.value(), depth.value());
        if !h.is_finite() || h <= 0.0 || u == 0.0 {
            return [0.0; 2];
        }
        let off = 1.0 - u * u / (water.gravity.value() * h);
        let scale = water.density.value() * u * u / (h * det::sqrt(det::max(off.abs(), NEAR)));
        let share = det::clamp(0.5 * (1.0 + off / NEAR), 0.0, 1.0);
        let ahead = if u > 0.0 { 1.0 } else { -1.0 };
        let [lift, moment] = [(self.below[0], self.above[0]), (self.below[1], self.above[1])]
            .map(|(below, above)| scale * ((1.0 - share) * ahead * above - share * below));
        [lift, moment]
    }
}

/// The speed in deep water at which a hull of midship section `midship` meets the resistance it has at `speed` in water
/// `depth` deep under `water`'s gravity (Lackenby 1963): never less than `speed`.
#[must_use]
pub fn deep_speed(water: &Water, depth: Meters, midship: SquareMeters, speed: MetersPerSecond) -> MetersPerSecond {
    let (v, h) = (speed.value().abs(), depth.value());
    if !h.is_finite() || h <= 0.0 || v <= 0.0 {
        return MetersPerSecond::new(v);
    }
    let blocked = 0.124_2 * det::max(midship.value() / (h * h) - 0.05, 0.0);
    let waves = 1.0 - det::sqrt(det::tanh(water.gravity.value() * h / (v * v)));
    MetersPerSecond::new(v / (1.0 - det::min(blocked + waves, MOST)))
}
