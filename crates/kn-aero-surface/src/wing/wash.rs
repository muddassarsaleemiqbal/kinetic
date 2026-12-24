//! What a wing does to the air of the surfaces behind and beside it (§2.4): the velocity its horseshoe vortices
//! induce away from its own strips, by the same law that gives its own downwash (`vortex.rs`).
//!
//! - **The wake** trails with the air, not with the wing: a wing at a high angle sends its wake over or under a
//!   tailplane level with it (Phillips, *Mechanics of Flight*, 2nd ed., 2010, §4.3; Etkin & Reid 1996, §2.3). Its
//!   roll-up and its sinking under its own downwash, a few degrees over a tail's arm, are left out.
//! - **Its thickness:** a line vortex is infinite on its own line, and a tail's strip may lie on one of a wing's. A real
//!   wake leaves the wing as a sheet and is smooth: each trailing leg is given a core, Vatistas's velocity (Vatistas,
//!   Kozel & Mih, *Exp. Fluids* 11, 1991, `n = 2`), `1/r` turned to `r / √(r⁴ + r_c⁴)`. The core grows over the first
//!   chord behind the wing from nothing to half the widest strip, so the legs of neighbouring strips run into one sheet
//!   there; beside the wing it is nothing, and two half wings that meet cancel each other's root legs exactly.

use core::f64::consts::PI;

use kn_math::{DVec3, det};

use super::{Wing, vortex};

/// A leg's core a chord behind the wing, of the widest strip. Smaller and the wash of a 12-strip wing jumps from leg to
/// leg (by a quarter at 0.3); larger and it spills off the wing's ends (an elliptic wing's far wash is 10 % low at 1).
/// At 0.5 it is smooth to 8 % and 5 % low.
const CORE: f64 = 0.5;

/// The velocity at `p` of a unit line from `a` to infinity along `d`, its core `core` across.
fn leg(p: DVec3, a: DVec3, d: DVec3, core: f64) -> DVec3 {
    let r = p - a;
    let (cross, length) = (d.cross(r), r.length());
    let across = cross.length_squared();
    let softened = det::sqrt(across * across + core * core * core * core);
    if core <= 0.0 || softened <= 0.0 || length <= 0.0 {
        return vortex::semi_infinite(p, a, d);
    }
    cross * ((1.0 + d.dot(r) / length) / (4.0 * PI * softened))
}

/// How [`leg`] goes as `d` turns towards `e`, square to it, and `core` grows by `grows` with it, each radian.
fn leg_turned(r: DVec3, (d, ways): (DVec3, [DVec3; 2]), (core, grows): (f64, [f64; 2])) -> [DVec3; 2] {
    let (cross, length) = (d.cross(r), r.length());
    let across = cross.length_squared();
    let softened = det::sqrt(across * across + core * core * core * core);
    if softened <= 1e-20 * length * length || length <= 0.0 {
        return [DVec3::ZERO; 2];
    }
    let along = 1.0 + d.dot(r) / length;
    let one = |e: DVec3, grows: f64| {
        let turned = e.cross(r);
        let wider = 2.0 * across * cross.dot(turned) + 2.0 * core * core * core * grows;
        let grown = turned * along + cross * (e.dot(r) / length) - cross * (along * wider / (softened * softened));
        grown / (4.0 * PI * softened)
    };
    [one(ways[0], grows[0]), one(ways[1], grows[1])]
}

impl Wing {
    /// Fills `weights`, one a strip, with the velocity at `p` (wing axes) that each strip adds for a unit of its
    /// circulation, the wake carried off along the unit vector `downstream`.
    pub fn wash_weights(&self, p: DVec3, downstream: DVec3, weights: &mut [DVec3]) {
        let widest = self.frames.iter().map(|f| f.length).fold(0.0, det::max);
        for (w, s) in weights.iter_mut().zip(&self.strips) {
            let core = |a: DVec3| {
                let behind = (p - a).dot(downstream) / det::max(s.chord.value(), 1e-9);
                CORE * widest * det::clamp(behind, 0.0, 1.0)
            };
            *w = vortex::segment(p, s.start, s.end) + leg(p, s.end, downstream, core(s.end))
                - leg(p, s.start, downstream, core(s.start));
        }
    }

    /// How [`Wing::wash`] at `p` goes as its wake, carried off along the unit vector `downstream`, turns towards each of `ways` (unit, square
    /// to it), each radian.
    #[must_use]
    pub fn wash_turned(&self, p: DVec3, downstream: DVec3, ways: [DVec3; 2]) -> [DVec3; 2] {
        let widest = self.frames.iter().map(|f| f.length).fold(0.0, det::max);
        let mut turned = [DVec3::ZERO; 2];
        for (s, g) in self.strips.iter().zip(&self.circulation) {
            let chord = det::max(s.chord.value(), 1e-9);
            let leg = |a: DVec3| {
                let behind = (p - a).dot(downstream) / chord;
                let grows = |e: DVec3| if (0.0..=1.0).contains(&behind) { (p - a).dot(e) / chord } else { 0.0 };
                let core = CORE * widest * det::clamp(behind, 0.0, 1.0);
                let grows = [CORE * widest * grows(ways[0]), CORE * widest * grows(ways[1])];
                leg_turned(p - a, (downstream, ways), (core, grows))
            };
            let (end, start) = (leg(s.end), leg(s.start));
            turned[0] += (end[0] - start[0]) * *g;
            turned[1] += (end[1] - start[1]) * *g;
        }
        [turned[0] * self.ground, turned[1] * self.ground]
    }

    /// The velocity at `p` (wing axes) that the wing adds to the air at its last solve, its wake carried off along the
    /// unit vector `downstream`; near the ground, what the ground leaves of it ([`Wing::set_ground`]).
    #[must_use]
    pub fn wash(&self, p: DVec3, downstream: DVec3) -> DVec3 {
        let mut weights = vec![DVec3::ZERO; self.strips.len()];
        self.wash_weights(p, downstream, &mut weights);
        self.summed(&weights)
    }

    /// The velocity its circulation gives where its strips' weights are `weights`.
    #[must_use]
    pub fn summed(&self, weights: &[DVec3]) -> DVec3 {
        weights.iter().zip(&self.circulation).fold(DVec3::ZERO, |sum, (u, g)| sum + *u * *g) * self.ground
    }
}

#[cfg(test)]
mod tests;
