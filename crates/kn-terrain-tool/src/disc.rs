//! A disc rolling through the ground on its own bearing: a plough's coulter that cuts ahead of it, or a harrow's concave blade that turns its soil aside
//! (`docs/catalogue/farm.md`, Soil disc; `docs/decisions.md` §983).
//!
//! A disc of radius `R` stands `d` deep in the ground, over a chord `L = 2 √(d (2R − d))` and a segment `A` of its face. Its plane is turned `β` from the way it goes.
//! Three things resist it.
//!
//! - **Its edge**, `t` thick, presses the ground down and ahead of it as a deep strip footing does, at Terzaghi's capacity `q` with Hansen's (1970) factors for its
//!   depth, `1 + 0.4 atan (D/B)` on the cohesion and `1 + 2 tan φ (1 − sin φ)² atan (D/B)` on the surcharge, and
//!   nothing at all on the soil's own weight, which is Hansen's `d_γ = 1` (Das, *Principles of Foundation
//!   Engineering*, the depth-factor table; the arc is taken below `D/B = 1` too, where the table steps). Only the front half of the rim in the ground goes down
//!   into it, so with the pressure square to the rim, `H = q t d` and `V = q t L / 2`, up: a disc has to be weighed down into the ground.
//! - **Its concave face** pushes a wall of soil, `L` wide and `A / L` deep on the mean, away along its own normal at `v sin β`, leaning over it by its dish as a raked blade does, so that it is drawn down too (R. J. Godwin, D. A. Seig and M. Allott, "Soil failure and force prediction for soil engaging
//!   discs", *Soil Use and Management* 3(3), 1987, as A. A. Al-Ghazal, PhD thesis, Cranfield 1989, sets it out). That is Reece's passive force `P`, square to the disc: `P sin β` of it is against the way it goes and `P cos β` to the side.
//! - **Its convex back.** A disc dished on a sphere of radius `S` clears the furrow's wall only where it is turned by more than `β_c = asin (L / 2S)`. Turned less,
//!   a share `1 − β / β_c` of its back scrubs on the wall, which pushes it square to the sphere there: back to the side, against its way by `sin β_c`, and up.
//!
//! Both faces rub on the soil, by its weight at rest (Jaky's `1 − sin φ`) and its adhesion. A disc that rolls turns about the lowest point of its rim, so most of the rub is up on one side of its
//! axle and down on the other, and only its component along the way, on the mean over the segment, drags. The rest, and the rim's own friction, hold the rim, and are what turns it on its bearing. One whose bearing
//! has seized is dragged through with all of it.

use kn_terrain_soil::{Footing, capacity};
use kn_units::{Meters, MetersPerSecond, Newtons, Pascals, Radians};

use crate::cutting::{Tool, cut};

/// The parts the segment is cut in to sum its rub.
const PARTS: u32 = 12;

/// A disc.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Disc {
    /// Its radius.
    pub radius: Meters,
    /// The radius of the sphere it is dished on; none for a flat one.
    pub sphere: Option<Meters>,
    /// How thick its edge is.
    pub edge: Meters,
    /// How far its plane is turned from the way it goes.
    pub angle: Radians,
}

/// The soil's forces on a disc, by the way each acts.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DiscForce {
    /// Level and in its plane, against its way, as it rolls.
    pub along: Newtons,
    /// Square to its plane, against the way its face goes.
    pub square: Newtons,
    /// Up.
    pub up: Newtons,
    /// The most that the soil holds its rim with: what turns it on its bearing, and drags on it more where that has seized.
    pub grip: Newtons,
}

impl DiscForce {
    /// The draft of a disc turned by `angle`, against its way: rolling, or with its bearing seized.
    #[must_use]
    pub fn draft(&self, angle: Radians, rolling: bool) -> Newtons {
        let (sin, cos) = (libm::sin(angle.value()), libm::cos(angle.value()));
        let along = self.along.value() + if rolling { 0.0 } else { self.grip.value() };
        Newtons::new(along * cos + self.square.value() * sin)
    }
}

impl Disc {
    /// A plough's plain coulter, 500 mm across and 5 mm thick.
    pub const COULTER: Self =
        Self { radius: Meters::new(0.25), sphere: None, edge: Meters::new(0.005), angle: Radians::new(0.0) };
    /// A harrow's concave blade, 560 mm across, on a sphere of 0.6 m, 5 mm thick, turned 18°.
    pub const HARROW: Self = Self {
        radius: Meters::new(0.28),
        sphere: Some(Meters::new(0.6)),
        edge: Meters::new(0.005),
        angle: Radians::new(18.0 * core::f64::consts::PI / 180.0),
    };

    /// The chord it stands in the ground over at `depth`, m, and its face's area in the ground, m².
    #[must_use]
    pub fn segment(&self, depth: Meters) -> [f64; 2] {
        let r = self.radius.value();
        let d = depth.value().clamp(0.0, r);
        let half = libm::sqrt(d * (2.0 * r - d));
        [2.0 * half, r * r * libm::acos((1.0 - d / r.max(1e-9)).clamp(-1.0, 1.0)) - (r - d) * half]
    }

    /// How far it must be turned for its back to clear the furrow's wall at `depth`.
    #[must_use]
    pub fn clears(&self, depth: Meters) -> Radians {
        let [chord, _] = self.segment(depth);
        Radians::new(self.sphere.map_or(0.0, |s| libm::asin((0.5 * chord / s.value().max(1e-9)).min(1.0))))
    }

    /// The force of `soil`, whose depth, strength and speed are the tool's there, on it. `alone`, the ground gives way to its sides too; in a gang each blade's
    /// neighbours have cut it. None for a disc that is not in the ground.
    #[must_use]
    pub fn force(&self, soil: &Tool, alone: bool) -> DiscForce {
        let [chord, area] = self.segment(soil.depth);
        let (r, t) = (self.radius.value(), self.edge.value());
        let d = soil.depth.value().min(r);
        if !(d > 0.0 && t > 0.0 && area > 0.0) {
            return DiscForce::default();
        }
        let (phi, c) = (soil.friction.value(), soil.cohesion);
        let q = {
            let deep = 0.5 * d;
            let strip = Footing::new(self.edge, Meters::new(0.5 * chord));
            // Hansen's table steps `k` from `D/B` to `atan D/B` at `D/B = 1`, which would jump a disc's draft by a
            // sixteenth as its edge reached its own thickness in the ground, so the arc is taken the whole way: it
            // meets the table from `D/B = 1` on and is up to a quarter under it (never over) for a shallower edge.
            let at = libm::atan(deep / t);
            let on_c = 1.0 + 0.4 * at;
            let on_q = 1.0 + 2.0 * libm::tan(phi) * (1.0 - libm::sin(phi)) * (1.0 - libm::sin(phi)) * at;
            let bears =
                |c: Pascals, z: f64| capacity(&strip, Meters::new(z), c, soil.friction, soil.unit_weight).value();
            // The three terms take their own depth factor, and the soil's own weight takes none (`d_γ = 1`).
            let heavy = bears(Pascals::new(0.0), 0.0);
            let over = bears(Pascals::new(0.0), deep) - heavy;
            (bears(c, deep) - heavy - over) * on_c + over * on_q + heavy
        };
        let presses = 0.5 * q * t * chord;
        let (mut along, mut up, mut square) = (q * t * d, presses, 0.0);
        let turned = self.angle.value().abs();
        // How far its dish leans the part of it that is in the ground from upright.
        let leans = self.sphere.map_or(0.0, |s| libm::asin(((r - 0.5 * d) / s.value().max(1e-9)).min(1.0)));
        // A wall of soil as wide as the chord, pushed along its own normal at `speed` by a face at `rake`: what it takes, and what it draws down with.
        let wall = |speed: f64, share: f64, rake: f64| {
            let wall = Tool {
                rake: Radians::new(rake),
                depth: Meters::new(area / chord),
                width: Meters::new(chord * share),
                crescents: alone,
                speed: MetersPerSecond::new(speed),
                ..*soil
            };
            cut(&wall).map_or([0.0; 2], |f| [f.draft.value(), f.vertical.value()])
        };
        let upright = core::f64::consts::FRAC_PI_2;
        let v = soil.speed.value().max(0.0);
        if turned > 0.0 {
            let [push, down] = wall(v * libm::sin(turned), 1.0, upright - leans);
            square += push;
            if self.sphere.is_some() {
                up -= down;
            }
        }
        let clears = self.clears(soil.depth).value();
        if turned < clears {
            let [push, _] = wall(v * libm::sin(clears - turned), 1.0 - turned / clears, upright);
            along += push * libm::sin(clears);
            square -= push * libm::cos(clears);
            up += push * libm::tan(leans);
        }
        // What the faces rub with, on both sides.
        let rests = (1.0 - libm::sin(phi)) * soil.unit_weight.value() * area / chord;
        let rub = soil.adhesion.value() + rests * libm::tan(soil.tool_friction.value());
        let (rub, drags) = (2.0 * area * rub, self.along(d));
        along += rub * drags;
        let grip = rub * (1.0 - drags) + presses * libm::tan(soil.tool_friction.value());
        let [along, square, up, grip] = [along, square, up, grip].map(Newtons::new);
        DiscForce { along, square, up, grip }
    }

    /// The mean over the segment `d` deep of the share of its motion that is along the way, where it turns about the rim's lowest point.
    fn along(&self, d: f64) -> f64 {
        let r = self.radius.value();
        let n = f64::from(PARTS);
        let (mut sum, mut all) = (0.0, 0.0);
        for i in 0..PARTS {
            let high = (f64::from(i) + 0.5) / n * d;
            let half = libm::sqrt((high * (2.0 * r - high)).max(0.0));
            for j in 0..PARTS {
                let off = (f64::from(j) + 0.5) / n * half;
                sum += half * high / libm::hypot(high, off).max(1e-12);
                all += half;
            }
        }
        if all > 0.0 { sum / all } else { 0.0 }
    }
}

#[cfg(test)]
mod tests;
