//! Every link's operational-space inverse inertia `Ω` (`omega.rs`), from a tree laid out flat.
//!
//! The recursion is that module's, `Ω = (1 − S D⁻¹ Uᵀ) Ωₚ (1 − U D⁻¹ Sᵀ) + S D⁻¹ Sᵀ`, about each joint's own point, where a free ball's `S` is
//! `(1, 0)` and its `S D⁻¹ Uᵀ` is `[[1, X], [0, 0]]`, `X = D⁻¹ B`: of what its parent answers with only what a force there moves that point by
//! comes through, `L`, and `Ω = [[D⁻¹ + X L Xᵀ, −X L], [·, L]]`.

use kn_body::Sv;
use kn_body::spatial::{crossed, crossing, outer};
use kn_math::{DMat3, DVec3};

use super::inertia::Sym;
use super::{Flat, Part, Turn, along};
use crate::Tree;

/// What a force, `(n, f)` about a point, sets a link going with there, `(ω, v)`: `[[aa, al], [alᵀ, ll]]`.
#[derive(Clone, Copy, Debug)]
struct Answer {
    aa: Sym,
    al: DMat3,
    ll: Sym,
}

/// What does not move.
const NONE: Answer = Answer { aa: Sym::splat(0.0), al: DMat3::ZERO, ll: Sym::splat(0.0) };

/// `a bᵀ`'s mean with its transpose.
fn by_transpose(a: &DMat3, b: &DMat3) -> Sym {
    // Each number is a row of `a` by a row of `b`.
    let (a, b) = (a.transpose(), b.transpose());
    super::inertia::Sym::mean(&DMat3::from_cols(
        DVec3::new(a.x_axis.dot(b.x_axis), a.y_axis.dot(b.x_axis), a.z_axis.dot(b.x_axis)),
        DVec3::new(a.x_axis.dot(b.y_axis), a.y_axis.dot(b.y_axis), a.z_axis.dot(b.y_axis)),
        DVec3::new(a.x_axis.dot(b.z_axis), a.y_axis.dot(b.z_axis), a.z_axis.dot(b.z_axis)),
    ))
}

impl Answer {
    fn mul(&self, f: Sv) -> Sv {
        let al = &self.al;
        let back = DVec3::new(al.x_axis.dot(f.ang), al.y_axis.dot(f.ang), al.z_axis.dot(f.ang));
        Sv::new(self.aa.mul(f.ang) + *al * f.lin, back + self.ll.mul(f.lin))
    }

    /// About the point `d` away.
    fn at(&self, d: DVec3) -> Self {
        let turned = crossed(&self.aa.whole(), d);
        let n = Sym::mean(&crossing(d, &(self.al + turned * 0.5)));
        let ll = Sym { on: self.ll.on - n.on * 2.0, off: self.ll.off - n.off * 2.0 };
        Self { aa: self.aa, al: self.al + turned, ll }
    }

    /// Its six columns.
    fn columns(&self) -> [Sv; 6] {
        let (aa, al, la, ll) = (self.aa.whole(), self.al, self.al.transpose(), self.ll.whole());
        [
            Sv::new(aa.x_axis, la.x_axis),
            Sv::new(aa.y_axis, la.y_axis),
            Sv::new(aa.z_axis, la.z_axis),
            Sv::new(al.x_axis, ll.x_axis),
            Sv::new(al.y_axis, ll.y_axis),
            Sv::new(al.z_axis, ll.z_axis),
        ]
    }
}

impl Part {
    /// Its answer about its joint's point, from its parent's there.
    #[inline]
    fn answers_as(&mut self, on: &Answer) -> Answer {
        match self.turn {
            Turn::Ball => {
                let x = self.dinv.times(&self.ia.al);
                let Answer { aa, al, ll } = on;
                let through = x * ll.whole();
                let own = |a: &DMat3, b: &DMat3| by_transpose(a, b);
                let twice = |s: Sym| s.plus(s);
                // What of the parent's turning comes through: `K D⁻¹`, nought for a free ball.
                let left = self.spring.plus(Sym::splat(self.armature));
                if left == Sym::splat(0.0) {
                    let turning = self.dinv.plus(own(&through, &x));
                    self.joint = turning.plus(*aa).plus(twice(own(al, &x)));
                    return Answer { aa: turning, al: -through, ll: *ll };
                }
                let e = self.dinv.times(&left.whole());
                let held = DMat3::IDENTITY - e;
                self.joint = (self.dinv.plus(own(&through, &x)))
                    .plus(own(&(held * aa.whole()), &held))
                    .plus(twice(own(&(held * *al), &x)));
                let turn = e * aa.whole() - x * al.transpose();
                let slide = e * *al - through;
                let back = own(&slide, &x);
                let aa = self.dinv.plus(own(&turn, &e));
                Answer { aa: Sym { on: aa.on - back.on, off: aa.off - back.off }, al: slide, ll: *ll }
            }
            Turn::Hinge | Turn::Slider => {
                let (s, by) = (along(self.turn, self.axis, DVec3::X), self.dinv.on.x);
                let t = on.mul(self.u);
                let k = by * (by * self.u.dot(t) + 1.0);
                self.joint = Sym { on: DVec3::X * k, off: DVec3::ZERO };
                // `Ω − (S tᵀ + t Sᵀ) / D + (Uᵀ t / D² + 1 / D) S Sᵀ`, the last shared between the two before it.
                let t = t * by - s * (0.5 * k);
                let take = |of: &Sym, s: DVec3, t: DVec3| {
                    let n = Sym::mean(&outer(s, t));
                    Sym { on: of.on - n.on * 2.0, off: of.off - n.off * 2.0 }
                };
                Answer {
                    aa: take(&on.aa, s.ang, t.ang),
                    al: on.al - outer(s.ang, t.lin) - outer(t.ang, s.lin),
                    ll: take(&on.ll, s.lin, t.lin),
                }
            }
            Turn::Weld | Turn::Root => *on,
        }
    }
}

impl Tree {
    /// [`Tree::compute_omega`] where it answers as it was laid out; whether it does.
    pub(crate) fn omega_flat(&mut self) -> bool {
        let Self { flat, links, .. } = self;
        let Some(flat) = flat.0.as_deref_mut().filter(|flat| flat.answers && flat.parts.len() == links.len()) else {
            return false;
        };
        flat.omega(links);
        flat.joints = true;
        true
    }

    /// [`Tree::joint_answer`] as [`Tree::omega_flat`] found it on the way, if the tree still answers so.
    pub(crate) fn joint_flat(&self, i: usize) -> Option<DMat3> {
        let flat = self.flat.0.as_deref().filter(|flat| flat.answers && flat.joints)?;
        flat.parts.get(i).filter(|p| matches!(p.turn, Turn::Ball | Turn::Hinge | Turn::Slider)).map(|p| p.joint.whole())
    }
}

impl Flat {
    fn omega(&mut self, links: &mut [crate::Link]) {
        let mut found: Vec<Answer> = Vec::with_capacity(self.parts.len());
        for (part, link) in self.parts.iter_mut().zip(links) {
            let answer = if part.turn == Turn::Root {
                let inverse = &self.root_inverse;
                Answer { aa: Sym::mean(&inverse.aa), al: inverse.al, ll: Sym::mean(&inverse.ll) }
            } else {
                let on = part.parent.and_then(|p| found.get(p)).map_or(NONE, |on| on.at(part.off));
                part.answers_as(&on)
            };
            link.dyn_.omega = answer.at(part.reach).columns();
            found.push(answer);
        }
    }
}
