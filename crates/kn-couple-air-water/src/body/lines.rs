//! All the wings of a body solved as one, and how what they feel goes with the body's motion.
//!
//! Solved in turn, each in the wash of the others (`wash.rs`), the wings of an aeroplane take several rounds of several Newton steps, and
//! the velocity Jacobian asked for that twelve times more. Here Newton's method works on every strip of every wing at once
//! ([`kn_aero_surface::Pull`]), from the circulation of the last step, and settles in two or three. The matrix it ends with then
//! gives the Jacobian by hand: how each strip's force goes with the air at it, how that air goes with the body's motion, and, from that matrix,
//! how the circulations answer. Where a section carries less at a higher angle, a strip as much as it can, or a wing stands square on to the air,
//! this gives way to the wings in turn, whose steps are held.

use kn_aero_surface::{Factors, Pull, Slopes, Sway, WingLoads, Wrench};
use kn_math::DVec3;

use super::{Medium, Mounted, Wash};

/// The most steps before the wings are solved in turn instead.
const STEPS: usize = 12;
/// They have settled when no circulation changed by more than this fraction of the largest: the step after it would change by its square.
const SETTLED: f64 = 1e-7;
/// The change after which the next step goes by the same matrix, a fraction of the largest circulation.
const NEAR: f64 = 1e-3;

/// The air at each wing's control points, or anything else there, by wing.
pub(super) type Points = Vec<Vec<DVec3>>;

/// Wings solved as one.
pub(super) struct Lines {
    factors: Factors,
    wash: Wash,
    /// The air each strip meets, its wing's axes, that wing's own wash apart.
    airs: Points,
}

impl Lines {
    /// Solves `wings` in `still`, the air at their control points without what they add themselves (body axes), where `wash` is
    /// how each washes the others. Returns what they feel too; `None` where they are to be solved in turn, their circulation as it was.
    pub(super) fn solve(wings: &mut [Mounted], still: &Points, wash: Wash, medium: &Medium) -> Option<(Self, Wrench)> {
        let before: Vec<Vec<f64>> = wings.iter().map(|m| m.wing.circulation().to_vec()).collect();
        let found = newton(wings, still, &wash, medium);
        let Some(factors) = found else {
            wings.iter_mut().zip(&before).for_each(|(m, g)| m.wing.recall(g));
            return None;
        };
        let (airs, feels) = felt(wings, still, &wash, medium);
        Some((Self { factors, wash, airs }, feels))
    }

    /// How what `wings` feel goes with the motion of the air past the body, at `air` past its centre as it turns at `spin`: each strip's own
    /// slopes ([`kn_aero_surface::Sway`]), the change of every circulation that the change of the air asks for, from the matrix they were
    /// solved with, and the wakes' turning with the air. `None` where a strip is in still air.
    pub(super) fn slopes(mut self, wings: &[Mounted], (air, spin): (DVec3, DVec3), medium: &Medium) -> Option<Slopes> {
        self.wash = self.wash.turned(wings);
        let mut strips = Vec::new();
        for (k, (m, local)) in wings.iter().zip(&self.airs).enumerate() {
            for (i, p) in m.wing.control_points().enumerate() {
                let pull = m.wing.pull(i, local, medium.sound)?;
                let sway = m.wing.sways(i, local, medium.density, medium.sound)?;
                strips.push(Standing { wing: k, strip: i, at: m.origin + m.turn * p, pull: pull.by, sway });
            }
        }
        let mut slopes = Slopes::default();
        for (k, e) in DVec3::AXES.into_iter().enumerate() {
            for (sum, (dv, dw)) in
                [&mut slopes.air, &mut slopes.spin].into_iter().zip([(e, DVec3::ZERO), (DVec3::ZERO, e)])
            {
                if let Some(sum) = sum.get_mut(k) {
                    *sum = self.sway(wings, &strips, (air, spin), (dv, dw));
                }
            }
        }
        Some(slopes)
    }

    /// How it goes with a change `(dv, dw)` of the air's velocity and the body's spin, for each unit of it.
    fn sway(
        &self,
        wings: &[Mounted],
        strips: &[Standing],
        (air, spin): (DVec3, DVec3),
        (dv, dw): (DVec3, DVec3),
    ) -> Wrench {
        let tilted = self.wash.tilted(wings, (air, spin), (dv, dw));
        // The air's change at each strip, its wing's axes, before any circulation answers it.
        let outside: Vec<DVec3> = strips
            .iter()
            .zip(tilted.iter().flatten())
            .map(|(s, tilt)| {
                wings.get(s.wing).map_or(DVec3::ZERO, |m| m.turn.inverse() * (dv - dw.cross(s.at) + *tilt))
            })
            .collect();
        let asks: Vec<f64> = strips
            .iter()
            .zip(&outside)
            .map(|(s, v)| s.pull.dot(*v) + s.sway.carries * s.sway.thickens.dot(*v))
            .collect();
        let answers = self.factors.solve(&asks);
        let mut by_wing: Vec<&[f64]> = Vec::with_capacity(wings.len());
        let mut rest = answers.as_slice();
        for m in wings {
            let (own, after) = rest.split_at(m.wing.strips().len().min(rest.len()));
            by_wing.push(own);
            rest = after;
        }
        let mut total = Wrench::default();
        for (s, outside) in strips.iter().zip(outside) {
            let (Some(m), Some(own)) = (wings.get(s.wing), by_wing.get(s.wing)) else { continue };
            let washed = self.wash.adds(wings, &by_wing, s.wing, s.strip);
            let met = outside + m.turn.inverse() * washed;
            let all = m.wing.own_wash(s.strip).zip(*own).fold(met, |v, (u, g)| v + u * *g);
            let force = s.sway.force * all
                + s.sway.by_circulation * own.get(s.strip).copied().unwrap_or(0.0)
                + s.sway.by_met * s.sway.thickens.dot(met);
            let span = m.wing.axes(s.strip).map_or(DVec3::ZERO, |a| a.span);
            let force = m.turn * force;
            total.force += force;
            total.moment += s.at.cross(force) + m.turn * span * s.sway.moment.dot(all);
        }
        total
    }
}

/// One strip of one wing where it stands: its control point, the body's axes, and how it goes with the air there, its wing's.
struct Standing {
    wing: usize,
    strip: usize,
    at: DVec3,
    pull: DVec3,
    sway: Sway,
}

/// Newton's method on all their strips; the factors of its last matrix. Once a step has changed no circulation by more than
/// [`NEAR`] the matrix hardly changes with the next, which goes by the same.
fn newton(wings: &mut [Mounted], still: &Points, wash: &Wash, medium: &Medium) -> Option<Factors> {
    let mut kept: Option<Factors> = None;
    for _ in 0..STEPS {
        let mut airs: Points = Vec::with_capacity(wings.len());
        for k in 0..wings.len() {
            let local = met(wings, k, still, wash);
            let wing = &mut wings.get_mut(k)?.wing;
            wing.meet(&local, medium.density);
            if !wing.settled() {
                return None;
            }
            airs.push(local);
        }
        let mut pulls = Vec::with_capacity(airs.iter().map(Vec::len).sum());
        for (m, local) in wings.iter().zip(&airs) {
            for i in 0..local.len() {
                pulls.push(m.wing.pull(i, local, medium.sound)?);
            }
        }
        let factors = match kept.take() {
            Some(factors) => factors,
            None => matrix(wings, &airs, &pulls, wash)?,
        };
        let misses: Vec<f64> = pulls.iter().map(|p| -p.residual).collect();
        let mut steps = factors.solve(&misses);
        let (mut change, mut largest) = (0.0_f64, 0.0_f64);
        for (m, local) in wings.iter_mut().zip(&airs) {
            let rest = steps.split_off(m.wing.strips().len().min(steps.len()));
            if !m.wing.stir(&steps, local) {
                return None;
            }
            change = steps.iter().fold(change, |c, s| c.max(s.abs()));
            largest = m.wing.circulation().iter().fold(largest, |l, g| l.max(g.abs()));
            steps = rest;
        }
        if change <= SETTLED * largest {
            return Some(factors);
        }
        kept = (change <= NEAR * largest).then_some(factors);
    }
    None
}

/// The factors of Newton's matrix where `wings` meet `airs` and their strips pull as `pulls`.
fn matrix(wings: &[Mounted], airs: &Points, pulls: &[Pull], wash: &Wash) -> Option<Factors> {
    let count = pulls.len();
    let mut cells = Vec::with_capacity(count * count);
    let mut pulls = pulls.iter();
    for (k, (m, local)) in wings.iter().zip(airs).enumerate() {
        for (i, pull) in (0..local.len()).zip(&mut pulls) {
            let by = m.turn * pull.by;
            for (j, other) in wings.iter().enumerate() {
                if j == k {
                    let own = m.wing.own_wash(i).enumerate();
                    cells.extend(own.map(|(j, u)| f64::from(u8::from(i == j)) - pull.by.dot(u)));
                } else {
                    let share = other.wing.spared();
                    cells.extend(wash.weights(k, j, i, other.wing.strips().len()).iter().map(|w| -share * by.dot(*w)));
                }
            }
        }
    }
    Factors::of(cells, count)
}

/// The air wing `k` meets, its own axes: `still` there and the others' wash.
fn met(wings: &[Mounted], k: usize, still: &Points, wash: &Wash) -> Vec<DVec3> {
    let (Some(m), Some(still)) = (wings.get(k), still.get(k)) else { return Vec::new() };
    let back = m.turn.inverse();
    still.iter().enumerate().map(|(i, v)| back * (*v + wash.at(wings, k, i))).collect()
}

/// The air each strip meets with their circulation as it stands, and what all of them feel, body axes about its centre.
fn felt(wings: &mut [Mounted], still: &Points, wash: &Wash, medium: &Medium) -> (Points, Wrench) {
    let (mut airs, mut total) = (Points::new(), Wrench::default());
    for k in 0..wings.len() {
        let local = met(wings, k, still, wash);
        let Some(m) = wings.get_mut(k) else { continue };
        m.wing.meet(&local, medium.density);
        let WingLoads { force, moment } = m.wing.feel(&local, medium.density, medium.sound);
        let force = m.turn * force;
        total.force += force;
        total.moment += m.turn * moment + m.origin.cross(force);
        airs.push(local);
    }
    (airs, total)
}

#[cfg(test)]
mod tests;
