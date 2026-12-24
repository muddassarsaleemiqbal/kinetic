//! Hydrofoils on a body (`docs/catalogue/aero.md`, `wing`, the marine variant): wings cut into strips, each met by the water it runs through at
//! its own speed, angle and depth ([`kn_hydro::Foil`]).
//!
//! A wing whose ends stand out of the water is a foil that finds its own height: what of it is in the water is what carries, so a boat on it
//! rises until less does, and rolls and pitches back the same way. Nothing here says that a boat flies. Air goes down such a wing from where
//! it cuts the surface, strip by strip, once a strip is driven so hard that its back breaks away from the water, and stays there until the
//! wing is let off again.

#[cfg(test)]
mod tests;

use kn_hydro::{Foil, Run, Water};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, Burden};
use kn_units::{Meters, MetersPerSecond, Newtons, Radians};

/// The angle a strip's back breaks away from the water at, next to air, and the one it takes the water back at, rad: 12° and 4°, this project's
/// figures about where surface-piercing struts have been seen to.
const BREAKS: (f64, f64) = (0.21, 0.07);

/// One arm of a wing, straight from its root to its tip.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Arm {
    /// Its root and its tip at the quarter chord, the body's axes.
    pub ends: [DVec3; 2],
    /// Its section.
    pub foil: Foil,
    /// How far its chord points up from the body's `x`.
    pub incidence: Radians,
    /// How many strips it is read in.
    pub strips: u32,
}

/// A wing of one or more arms that share one span.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hydrofoil {
    /// Its arms.
    pub arms: Vec<Arm>,
    /// Which strips air has got down to, arm by arm from the root out.
    aired: Vec<Vec<bool>>,
}

/// What a wing did over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flown {
    /// What it carried up, and what it held back along its body's `x`.
    pub lift: Newtons,
    /// Its drag.
    pub drag: Newtons,
    /// Its area in the water as it is made, m².
    pub wetted: f64,
    /// The share of that which cavitates, and that air has got to.
    pub cavitates: f64,
    /// Aired.
    pub aired: f64,
}

/// A strip in the water: where it is, its share of the arm, how deep.
struct Strip {
    at: DVec3,
    width: f64,
    depth: f64,
}

impl Arm {
    /// Its strips from the root out, as they lie at `place` under `surface`: the width of each that is in the water.
    fn lies(&self, place: &impl Fn(DVec3) -> DVec3, surface: &dyn Fn(DVec3) -> Meters) -> Vec<Strip> {
        let count = f64::from(self.strips.max(1));
        let [root, tip] = self.ends;
        let width = (tip - root).length() / count;
        (0..self.strips)
            .map(|k| {
                let ends = [f64::from(k), f64::from(k) + 1.0].map(|s| place(root.lerp(tip, s / count)));
                let [near, far] = ends.map(|p| surface(p).value() - p.y);
                // The share of it under water, from its deeper end.
                let (low, high) = (det::min(near, far), det::max(near, far));
                let share = if low >= 0.0 {
                    1.0
                } else if high <= 0.0 {
                    0.0
                } else {
                    high / (high - low)
                };
                let middle = if near >= far { 0.5 * share } else { 1.0 - 0.5 * share };
                let at = ends[0].lerp(ends[1], middle);
                Strip { at, width: width * share, depth: det::max(surface(at).value() - at.y, 0.0) }
            })
            .collect()
    }
}

impl Hydrofoil {
    /// A wing of `arms`, wetted all over.
    #[must_use]
    pub fn new(arms: Vec<Arm>) -> Self {
        let aired = arms.iter().map(|a| (0..a.strips).map(|_| false).collect()).collect();
        Self { arms, aired }
    }

    /// A V of two arms like one another from `root` out to `tip` and its mirror across the body's `z`.
    #[must_use]
    pub fn vee(root: DVec3, tip: DVec3, foil: Foil, incidence: Radians, strips: u32) -> Self {
        let other = DVec3::new(tip.x, tip.y, -tip.z);
        Self::new([tip, other].map(|tip| Arm { ends: [root, tip], foil, incidence, strips }).to_vec())
    }

    /// Puts the water's forces of the coming step on `body`: its surface `surface` metres up under a point, moving by `flow` at one.
    pub fn load(
        &mut self,
        world: &mut impl Burden,
        body: BodyId,
        water: &Water,
        surface: &dyn Fn(DVec3) -> Meters,
        flow: &dyn Fn(DVec3) -> DVec3,
    ) -> Flown {
        let mut out = Flown::default();
        let (Some(pose), Some((v, w))) = (world.pose(body), world.velocity(body)) else { return out };
        let place = |p: DVec3| pose.transform_point(p);
        let lies: Vec<Vec<Strip>> = self.arms.iter().map(|arm| arm.lies(&place, surface)).collect();
        // The span the wing has in the water, seen from above its body, and its mean chord there.
        let starboard = pose.rotation * DVec3::Z;
        let (mut span, mut area) = (0.0, 0.0);
        for (arm, strips) in self.arms.iter().zip(&lies) {
            let along = pose.rotation * (arm.ends[1] - arm.ends[0]).normalize_or_zero();
            let width: f64 = strips.iter().map(|s| s.width).sum();
            span += width * along.dot(starboard).abs();
            area += width * arm.foil.chord.value();
        }
        if area <= 0.0 {
            self.aired.iter_mut().flatten().for_each(|a| *a = false);
            return out;
        }
        let ahead = pose.rotation * DVec3::X;
        for ((arm, strips), aired) in self.arms.iter().zip(&lies).zip(&mut self.aired) {
            let along = (pose.rotation * (arm.ends[1] - arm.ends[0])).normalize_or_zero();
            let normal = square(ahead, along, pose.rotation * DVec3::Y);
            // Air comes down from the tip.
            let mut open = strips.last().is_some_and(|s| s.width < 0.999 * strip_width(arm));
            for (strip, dry) in strips.iter().zip(aired).rev() {
                if strip.width <= 0.0 {
                    *dry = false;
                    continue;
                }
                let past = flow(strip.at) - (v + w.cross(strip.at - pose.position));
                let (runs, rises) = (-past.dot(ahead), past.dot(normal));
                let speed = det::hypot(runs, rises);
                if speed < 0.1 {
                    continue;
                }
                let angle = det::atan2(rises, runs) + arm.incidence.value();
                let (breaks, takes) = BREAKS;
                *dry = open && angle.abs() > if *dry { takes } else { breaks };
                open = *dry;
                let run = Run {
                    speed: MetersPerSecond::new(speed),
                    angle: Radians::new(angle),
                    depth: Meters::new(strip.depth),
                    span: Meters::new(span),
                    aspect: span * span / area,
                    aired: *dry,
                };
                let carries = arm.foil.carries(&run, water);
                let part = strip.width * arm.foil.chord.value();
                let push = 0.5 * water.density.value() * speed * speed * part;
                let with = (ahead * -runs + normal * rises) / speed;
                let lifts = (ahead * rises + normal * runs) / speed;
                let force = (lifts * carries.lift + with * carries.drag) * push;
                world.apply_force(body, force, strip.at);
                out.lift += Newtons::new(force.y);
                out.drag += Newtons::new(-force.dot(ahead));
                out.wetted += part;
                out.cavitates += if carries.cavitates { part } else { 0.0 };
                out.aired += if *dry { part } else { 0.0 };
            }
            // The spray where it cuts the surface.
            if let Some(cut) = strips.iter().rev().find(|s| s.width > 0.0)
                && strips.last().is_some_and(|s| s.width < 0.999 * strip_width(arm))
            {
                let past = flow(cut.at) - (v + w.cross(cut.at - pose.position));
                let force = past * (past.length() * 0.5 * water.density.value() * arm.foil.spray());
                world.apply_force(body, force, cut.at);
                out.drag += Newtons::new(-force.dot(ahead));
            }
        }
        out.cavitates /= out.wetted.max(1e-9);
        out.aired /= out.wetted.max(1e-9);
        out
    }
}

/// How wide each of an arm's strips is.
fn strip_width(arm: &Arm) -> f64 {
    (arm.ends[1] - arm.ends[0]).length() / f64::from(arm.strips.max(1))
}

/// The way square to a wing that runs out `along` on a body heading `ahead`, on the side of `up`.
fn square(ahead: DVec3, along: DVec3, up: DVec3) -> DVec3 {
    let normal = ahead.cross(along).normalize_or(up);
    if normal.dot(up) < 0.0 { -normal } else { normal }
}
