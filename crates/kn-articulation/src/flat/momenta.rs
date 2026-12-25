//! The links' momenta kept through a substep's move (`momentum.rs`), on a tree laid out flat: the same solve, `M q̇ = Jᵀ p` by iterative
//! refinement ([`Tree::move_to`]), with each link's part of it about its joint's point.

use kn_body::Sv;
use kn_math::{DVec3, det};

use super::{Flat, Part, Turn, along};
use crate::Tree;
use crate::momentum::REFINE;

/// What a refinement works on for a link.
#[derive(Clone, Copy, Debug)]
struct Work {
    /// What its momentum and its joint's armature lack, that summed with its children's, and that as they pass it on.
    lack: Sv,
    spring: DVec3,
    all: Sv,
    sp: Sv,
    su: DVec3,
    /// Its velocity's change.
    dv: Sv,
    /// Its joint's rate before the last solve.
    qd: DVec3,
}

/// Nothing yet.
const NONE: Work = Work {
    lack: Sv::ZERO,
    spring: DVec3::ZERO,
    all: Sv::ZERO,
    sp: Sv::ZERO,
    su: DVec3::ZERO,
    dv: Sv::ZERO,
    qd: DVec3::ZERO,
};

impl Part {
    /// `Sᵀ f`.
    pub(super) fn onto(&self, f: Sv) -> DVec3 {
        match self.turn {
            Turn::Ball => f.ang,
            Turn::Hinge => DVec3::new(self.axis.dot(f.ang), 0.0, 0.0),
            Turn::Slider => DVec3::new(self.axis.dot(f.lin), 0.0, 0.0),
            Turn::Weld | Turn::Root => DVec3::ZERO,
        }
    }

    /// `U x`.
    pub(super) fn pull(&self, x: DVec3) -> Sv {
        match self.turn {
            Turn::Ball => {
                let al = &self.ia.al;
                Sv::new(self.ia.aa.mul(x), DVec3::new(al.x_axis.dot(x), al.y_axis.dot(x), al.z_axis.dot(x)))
            }
            Turn::Hinge | Turn::Slider => self.u * x.x,
            Turn::Weld | Turn::Root => Sv::ZERO,
        }
    }

    /// `D⁻¹ (u − Uᵀ v)`.
    pub(super) fn answer(&self, u: DVec3, v: Sv) -> DVec3 {
        match self.turn {
            Turn::Ball => self.dinv.mul(u - self.ia.aa.mul(v.ang) - self.ia.al * v.lin),
            Turn::Hinge | Turn::Slider => DVec3::new(self.dinv.on.x * (u.x - self.u.dot(v)), 0.0, 0.0),
            Turn::Weld | Turn::Root => DVec3::ZERO,
        }
    }
}

impl Flat {
    /// Finds what the links' momenta lack of `p`, each about its centre, and the joints' armatures of the rates in `held`, and gives the largest
    /// number of what that asks of the joints and the flying root (`Tree::generalized`).
    fn lacks(&self, work: &mut [Work], p: &[Sv], held: &[(f64, DVec3)]) -> f64 {
        for (((w, part), p), &(arm, qd)) in work.iter_mut().zip(&self.parts).zip(p).zip(held) {
            let r = part.reach;
            let lin = p.lin - part.v.point_velocity(r) * part.mass;
            w.lack = Sv::new(p.ang - part.own.mul(part.v.ang) + r.cross(lin), lin);
            w.spring = (qd - part.qd) * arm;
            w.all = w.lack;
        }
        let mut most: f64 = 0.0;
        for i in (0..self.parts.len()).rev() {
            let (Some(part), Some(&Work { all, spring, .. })) = (self.parts.get(i), work.get(i)) else { continue };
            if part.turn == Turn::Root {
                most = det::max(det::max(most, all.ang.length()), all.lin.length());
                continue;
            }
            if part.turn != Turn::Weld {
                let u = part.onto(all) + spring;
                most = [u.x, u.y, u.z].iter().fold(most, |most, k| det::max(most, k.abs()));
            }
            if let Some(on) = part.parent.and_then(|p| work.get_mut(p)) {
                on.all += all.shift_force(part.off);
            }
        }
        most
    }

    /// Moves the joints' rates and the flying root's by what the last [`Flat::lacks`] found, as impulses at rest.
    fn give(&mut self, work: &mut [Work]) {
        for w in work.iter_mut() {
            w.sp = -w.lack;
        }
        for i in (0..self.parts.len()).rev() {
            let (Some(part), Some(w)) = (self.parts.get(i), work.get_mut(i)) else { continue };
            w.su = w.spring - part.onto(w.sp);
            let up = w.sp + part.pull(part.answer(w.su, Sv::ZERO));
            if let Some(on) = part.parent.and_then(|p| work.get_mut(p)) {
                on.sp += up.shift_force(part.off);
            }
        }
        for i in 0..self.parts.len() {
            let (Some(part), Some(&w)) = (self.parts.get_mut(i), work.get(i)) else { continue };
            let on = part.parent.and_then(|p| work.get(p)).map_or(Sv::ZERO, |on| on.dv.shift_motion(part.off));
            let dv = if part.turn == Turn::Root {
                let d = -self.root_inverse.mul_motion(w.sp);
                (self.w, self.v) = (self.w + d.ang, self.v + d.lin);
                d
            } else {
                let dqd = part.answer(w.su, on);
                part.qd += dqd;
                on + along(part.turn, part.axis, dqd)
            };
            if let Some(w) = work.get_mut(i) {
                w.dv = dv;
            }
        }
        self.turn();
    }

    /// Finds the links' velocities at the rates as they stand.
    fn turn(&mut self) {
        let root = Sv::new(self.w, self.v);
        for i in 0..self.parts.len() {
            let (before, after) = self.parts.split_at_mut(i);
            let Some(part) = after.first_mut() else { return };
            let on = part.parent.and_then(|p| before.get(p)).map_or(Sv::ZERO, |on| on.v.shift_motion(part.off));
            part.v = if part.turn == Turn::Root { root } else { on + along(part.turn, part.axis, part.qd) };
        }
    }

    /// [`Tree::move_to`]: the rates that keep the links' momenta `p` and the armatures' shares `held`, refined until what is left is `enough` of
    /// what there was, or as far as rounding lets it.
    fn keep(&mut self, p: &[Sv], held: &[(f64, DVec3)], enough: f64) {
        let mut work = vec![NONE; self.parts.len()];
        let (mut last, mut first) = (f64::INFINITY, f64::INFINITY);
        let mut root = (self.w, self.v);
        for solve in 0..=REFINE + 1 {
            let left = self.lacks(&mut work, p, held);
            if solve > 0 && left > last {
                // The last solve made it worse: back to before it.
                for (part, w) in self.parts.iter_mut().zip(&work) {
                    part.qd = w.qd;
                }
                (self.w, self.v) = root;
                self.turn();
                return;
            }
            if solve == 0 {
                first = left;
            }
            if left == 0.0 || left > 0.5 * last || solve > REFINE || left <= enough * first && solve > 0 {
                return;
            }
            last = left;
            for (part, w) in self.parts.iter().zip(work.iter_mut()) {
                w.qd = part.qd;
            }
            root = (self.w, self.v);
            self.give(&mut work);
        }
    }

    /// Finds the inertias where it stands with its joints' own armatures alone, and moves its rates to what keeps the momenta `p` and the
    /// armatures' shares `held` ([`Flat::keep`]); its accelerations there before that too if `whole`. False if its inertias are singular.
    #[must_use]
    fn settle(&mut self, p: &[Sv], held: &[(f64, DVec3)], enough: f64, whole: bool) -> bool {
        for part in &mut self.parts {
            part.tau = part.drive - part.qd * part.damping;
            part.armature = part.lent;
        }
        self.stand();
        if !self.pass(0.0) {
            return false;
        }
        if whole {
            self.accelerate();
        }
        self.keep(p, held, enough);
        true
    }

    /// Puts what [`Flat::settle`] left into `tree`, whose links stand where they stood: its rates and velocities, what it answers with, and
    /// what its joints' loads are read from (`transmitted.rs`).
    fn settle_into(mut self: Box<Self>, tree: &mut Tree) {
        self.settled = true;
        for (l, p) in tree.links.iter_mut().zip(&self.parts) {
            let dy = &mut l.dyn_;
            let r = p.reach;
            (dy.pa1, dy.c, dy.vb) = (p.bias.shift_force(-r), p.c.shift_motion(r), p.vb.shift_motion(r));
            (dy.tau, dy.qdd) = (p.force(), p.qdd);
            dy.ia = p.ia.about(-r);
        }
        self.put_into(tree);
    }
}

impl Tree {
    /// Moves its rates to what keeps its links' momenta `p` and its armatures' shares `held` ([`Tree::move_to`]), laid out as `flat` where it
    /// stands; its accelerations there are found before that too if `whole`. Left as it was if its inertias are singular.
    pub(crate) fn settle_flat(
        &mut self,
        mut flat: Box<Flat>,
        (p, held): (&[Sv], &[(f64, DVec3)]),
        enough: f64,
        whole: bool,
    ) {
        if flat.settle(p, held, enough, whole) {
            flat.settle_into(self);
        } else {
            flat.give_up(self);
        }
    }
}
