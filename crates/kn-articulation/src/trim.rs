//! Letting go of a joint stop's held push where the joint would not lean on it (`kn-constraint`, `held.rs`; #43).
//!
//! A stop's last impulse is held as a force through the next free motion, a prediction that the joint leans on it as it
//! did. After an impact it does not: the impulse was the moving parts' momentum, spent in one substep, and held whole
//! it throws the joint off the stop. On a joint that sees a light part between heavy ones the throw is violent: 121 kN
//! on the stops of sub-gram sliders carrying 171 kg threw them at 248 m/s within one free motion.
//!
//! A stop only pushes, and only while the joint does not leave it: `λ ≥ 0`, `q̈ ≥ 0` away from it, one or the other
//! nothing (Signorini's conditions on accelerations; Featherstone, *Rigid Body Dynamics Algorithms*, 2008, §11.2). So the
//! most a stop can be holding is the push that keeps its joint from leaving, given every other held force, and its kept
//! push is cut to that where it is more: nothing where the joint leaves of itself. A steady load's push is that very
//! push and stays. The pushes answer each other through the tree, so they are found together, by turns (projected
//! Gauss-Seidel), from each one's response, which the articulated-body pass gives exactly: the accelerations are linear
//! in the forces.

use kn_body::Pose;
use kn_math::DVec3;

use crate::Tree;
use crate::dynamics::el;

/// How far short of its kept push a joint may lean and the push still be held whole: a steady load's push is a substep
/// old, and moves by about this much in one.
const SLACK: f64 = 0.02;
/// The most turns over a tree's stops, and the change of a share they end at.
const TURNS: usize = 200;
const SETTLED: f64 = 1e-6;

/// The share of its kept push each of `stops` is leaned on with, between its floor's and the whole: from their joints'
/// accelerations off them with none held, `free`, and those each kept push adds, `answers`, by turns (projected
/// Gauss-Seidel).
fn leaned(free: &[f64], answers: &[Vec<f64>], stops: &[Trim]) -> Vec<f64> {
    let mut shares = vec![1.0; stops.len()];
    for _ in 0..TURNS {
        let mut change = 0.0_f64;
        for (i, (s, &away)) in stops.iter().zip(free).enumerate() {
            let own = answers.get(i).and_then(|c| c.get(i)).copied().unwrap_or(0.0);
            let others: f64 = answers
                .iter()
                .zip(&shares)
                .enumerate()
                .filter(|&(k, _)| k != i)
                .map(|(_, (c, share))| c.get(i).copied().unwrap_or(0.0) * share)
                .sum();
            let want = -(away + others) / own;
            // A joint its own push does not move says nothing: held whole.
            let want = if own > 0.0 && want.is_finite() { want } else { 1.0 };
            let least = kn_math::det::clamp(s.floor / s.kept.abs(), 0.0, 1.0);
            let want = kn_math::det::clamp(want, least, 1.0);
            if let Some(share) = shares.get_mut(i) {
                change = kn_math::det::max(change, (want - *share).abs());
                *share = want;
            }
        }
        if change < SETTLED {
            break;
        }
    }
    shares
}

/// A stop's push being trimmed: its place in the held forces, its link, the push kept (signed along the joint's
/// coordinate) and the least of it to hold.
struct Trim {
    held: usize,
    link: usize,
    kept: f64,
    floor: f64,
}

impl Tree {
    /// Cuts each held stop's push to what its joint would lean on it with at the substep's start, no less than its
    /// floor. The tree is left as it stood, its last accelerations too where nothing was cut.
    pub fn trim_stops(&mut self, statics: &[Pose], g: DVec3, h: f64) {
        let stops: Vec<Trim> = self
            .held
            .iter()
            .enumerate()
            .filter_map(|(held, k)| k.stop.map(|s| Trim { held, link: k.link, kept: k.tau.x, floor: s.floor }))
            .filter(|s| s.kept != 0.0)
            .collect();
        if stops.is_empty() {
            return;
        }
        let last: Vec<DVec3> = self.links.iter().map(|l| l.dyn_.qdd).collect();
        let slides: Vec<Option<DVec3>> = self.links.iter().map(|l| l.slide.as_ref().map(|s| s.acc)).collect();
        if self.cut(&stops, statics, g, h) {
            return;
        }
        for ((l, qdd), acc) in self.links.iter_mut().zip(last).zip(slides) {
            l.dyn_.qdd = qdd;
            if let (Some(s), Some(acc)) = (l.slide.as_deref_mut(), acc) {
                s.acc = acc;
            }
        }
    }

    /// [`Tree::trim_stops`] over `stops`: whether any push was cut.
    fn cut(&mut self, stops: &[Trim], statics: &[Pose], g: DVec3, h: f64) -> bool {
        // What each push is over what its joint leans with is no more than its joint's acceleration off it over its answer
        // to a force with its parent's motion as it is, which a parent free to answer too only adds to.
        let leaving = self.leaving(stops, statics, g, h);
        let over = |s: &Trim, away: f64| {
            let answer = self.links.get(s.link).map_or(0.0, |l| el(&l.dyn_.dinv, 0, 0));
            away > SLACK * s.kept.abs() * answer
        };
        if !stops.iter().zip(leaving).any(|(s, away)| over(s, away)) {
            return false;
        }
        for s in stops {
            self.set_push(s, 0.0);
        }
        let free = self.leaving(stops, statics, g, h);
        // Each stop's joints' answer to one of its kept pushes, by columns.
        let mut answers = Vec::with_capacity(stops.len());
        for s in stops {
            self.set_push(s, s.kept);
            let with = self.leaving(stops, statics, g, h);
            self.set_push(s, 0.0);
            answers.push(with.iter().zip(&free).map(|(a, b)| a - b).collect::<Vec<f64>>());
        }
        let shares = leaned(&free, &answers, stops);
        let mut cut = false;
        for (s, share) in stops.iter().zip(shares) {
            let whole = share >= 1.0 - SLACK;
            cut |= !whole;
            self.set_push(s, if whole { s.kept } else { share * s.kept });
        }
        if cut {
            // The accelerations the free motion starts from.
            self.leaving(stops, statics, g, h);
        }
        cut
    }

    /// Each stop's joint's acceleration off its stop, with the forces held as they stand.
    fn leaving(&mut self, stops: &[Trim], statics: &[Pose], g: DVec3, h: f64) -> Vec<f64> {
        if !self.articulated_body(statics, g, h) {
            return vec![0.0; stops.len()];
        }
        stops.iter().map(|s| self.links.get(s.link).map_or(0.0, |l| l.dyn_.qdd.x * s.kept.signum())).collect()
    }

    fn set_push(&mut self, s: &Trim, push: f64) {
        if let Some(k) = self.held.get_mut(s.held) {
            k.tau.x = push;
        }
    }
}

#[cfg(test)]
mod tests;
