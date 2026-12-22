//! Joint stops leaned on through the free motion (`kn-constraint`, `held.rs`; #43).
//!
//! A stop's last impulse says that the joint leans on it, not how hard it will through the next free motion. Held as a
//! force, as a loop joint's is, it fails twice. After an impact the impulse was the moving parts' momentum, spent in one
//! substep, and held whole it throws the joint off the stop: 121 kN on the stops of sub-gram sliders carrying 171 kg
//! threw them at 248 m/s within one free motion. And while a chain straightens under a load the push it needs changes
//! manyfold within a substep: held at any one value, it does work no stop does, and a 171 kg load caught by a chain of
//! sliders on their stops was thrown up at 80 m/s.
//!
//! So a stop is what it is, a constraint: it only pushes, and only while the joint does not leave it: `λ ≥ 0`, `q̈ ≥ 0`
//! away from it, one or the other nothing (Signorini's conditions on accelerations; Featherstone, *Rigid Body Dynamics
//! Algorithms*, 2008, §11.2). At each stage of each Runge-Kutta step every stop the joints leaned on last substep takes
//! the push that keeps its joint from moving onto it, whatever the links' motion then asks, and does no work; the rows
//! then solve only the change in the push's impulse over the substep. A joint held still by its stop is, for the stage,
//! no joint: the articulated-body passes carry its link's whole inertia across it (`D⁻¹ = 0`), and the push is what is
//! left of its equation of motion, `λ = Uᵀ a − u` (Featherstone, table 7.1, with `q̈ = 0`).
//!
//! Which joints are held is found by turns: held ones whose stop would have to pull are let go, let-go ones that would
//! move onto their stop are held, until none changes. All that are wrong change together for the first few turns, then
//! the first alone, the least-index rule under which principal pivoting ends for a mass matrix's symmetric positive
//! definite problem (Murty, "Note on a Bard-type scheme for solving the complementarity problem", *Opsearch* 11, 1974).
//! Each stage starts from the last one's joints, so a steady lean takes one pass.
//!
//! That needs one mass matrix whichever joints are held. The balls' conditioning floors (`dynamics.rs`, `BALL_CONDITION`)
//! are shares of the inertia the articulated-body pass finds beyond them, which holding a joint changes; found anew at
//! each pass they could leave a joint that moved onto its stop when let go and pulled on it when held, and gave a gram
//! link under 64 kg speed at each change. So they are found once a free motion, with every joint leaned on held, where
//! the inertias beyond are greatest, and kept.
//!
//! What an external row (a muscle, a tyre, a hand) loads a stop with is no part of the free motion, so there a stop holds
//! at least its floor ([`crate::HeldStop::floor`]), and the lean beyond it.

use kn_body::Pose;
use kn_math::DVec3;

use crate::Tree;
use crate::dynamics::{BALL_CONDITION, u_mul, ut};

/// The turns in which every joint that is wrong changes, and the most turns a stage takes.
const TOGETHER: usize = 8;
const TURNS: usize = 200;
/// A pull on a stop, or a joint's force onto it, below this share of the forces it is left from is rounding: ten times what a
/// ball at its conditioning floor leaves of them (`BALL_CONDITION`).
const ROUNDING: f64 = 1e-7;

/// A stop its joint may lean on through a substep's free motion.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Lean {
    /// Its place in the held forces.
    held: usize,
    link: usize,
    /// Which way it pushes along the joint's coordinate, 1 or -1.
    away: f64,
    /// The push it holds whatever the joint does, and the impulse of what the joint leaned on it beyond that so far.
    floor: f64,
    leaned: f64,
}

/// The stops leaned on through a free motion, and whether the balls' floors have been found for it.
#[derive(Clone, Debug, Default)]
pub struct Leaning {
    pub(crate) stops: Vec<Lean>,
    conditioned: bool,
}

impl Tree {
    /// Readies the held stops for a free motion: each holds its floor, and its joint is taken to lean on it as it did.
    pub(crate) fn begin_leaning(&mut self) {
        self.release_joints();
        self.leaning = Leaning::default();
        let Self { held, links, leaning, .. } = self;
        for (at, k) in held.iter_mut().enumerate() {
            let Some(stop) = k.stop.filter(|_| k.tau.x != 0.0) else { continue };
            let (away, floor) = (k.tau.x.signum(), kn_math::det::clamp(stop.floor, 0.0, k.tau.x.abs()));
            k.tau.x = away * floor;
            leaning.stops.push(Lean { held: at, link: k.link, away, floor, leaned: 0.0 });
            if let Some(l) = links.get_mut(k.link) {
                l.dyn_.locked = true;
            }
        }
    }

    /// The articulated-body pass of a stage that counts for `weight` seconds of the free motion, with the joints that lean
    /// on their stops held still by them (`steps` as in [`Tree::articulated_body_with`]).
    pub(crate) fn leaning_pass(&mut self, statics: &[Pose], g: DVec3, steps: (f64, f64), weight: f64) -> bool {
        if self.leaning.stops.is_empty() {
            return self.articulated_body_with(statics, g, steps, Some(BALL_CONDITION));
        }
        let mut leaning = core::mem::take(&mut self.leaning);
        let mut turn = 0;
        let found = loop {
            let condition = (!core::mem::replace(&mut leaning.conditioned, true)).then_some(BALL_CONDITION);
            if !self.articulated_body_with(statics, g, steps, condition) {
                break false;
            }
            turn += 1;
            if turn == TURNS || !self.change_leans(&leaning.stops, turn <= TOGETHER) {
                break true;
            }
        };
        for s in &mut leaning.stops {
            s.leaned += weight * kn_math::det::max(self.push(s), 0.0);
        }
        self.leaning = leaning;
        found
    }

    /// Holds the joints that would move onto their stops and lets go of those that would be pulled, `all` of them or the
    /// first; whether any was.
    fn change_leans(&mut self, leaning: &[Lean], all: bool) -> bool {
        let mut changed = false;
        for s in leaning {
            let Some(dy) = self.links.get_mut(s.link).map(|l| &mut l.dyn_) else { continue };
            // What the parent's motion asks of the joint and what is on it: held, their difference is the stop's push;
            // let go, the joint's acceleration goes as it, the other way.
            let (asked, given) = (ut(&dy.u, dy.a - u_mul(&dy.s, dy.qdd)).x, dy.uu.x);
            let right = if dy.locked { asked - given } else { given - asked } * s.away;
            if right < -ROUNDING * (asked.abs() + given.abs()) {
                dy.locked = !dy.locked;
                changed = true;
                if !all {
                    break;
                }
            }
        }
        changed
    }

    /// What a stop pushes its joint with beyond its floor, away from it, at the last pass's accelerations.
    fn push(&self, s: &Lean) -> f64 {
        let dy = self.links.get(s.link).map(|l| &l.dyn_).filter(|dy| dy.locked);
        dy.map_or(0.0, |dy| s.away * (ut(&dy.u, dy.a).x - dy.uu.x))
    }

    /// Ends a free motion of `h`: its joints are free again, and each stop's held push is the mean of what it held, whose
    /// impulse its row takes back.
    pub(crate) fn end_leaning(&mut self, h: f64) {
        self.release_joints();
        for s in core::mem::take(&mut self.leaning).stops {
            if let Some(k) = self.held.get_mut(s.held) {
                k.tau.x = s.away * (s.floor + s.leaned / h);
            }
        }
    }

    fn release_joints(&mut self) {
        for l in &mut self.links {
            l.dyn_.locked = false;
        }
    }
}

#[cfg(test)]
mod tests;
