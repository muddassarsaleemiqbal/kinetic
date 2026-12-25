//! What a tree laid out flat answers impulses with while springs on its joints push back (`sprung.rs`).

use kn_body::Si;
use kn_math::{DMat3, DVec3};

use super::inertia::{Inertia, Sym, across};
use super::{Flat, Part, Turn};
use crate::Tree;
use crate::dynamics::invert_spatial;

impl Part {
    /// Finds `U` and `D⁻¹` with `spring` on its joint's coordinates beside its armature, its inertia with its children's in `ia`, and adds
    /// what it passes on to `parent`.
    #[inline]
    fn pass_sprung(&mut self, spring: &DMat3, parent: Option<&mut Self>) {
        match self.turn {
            Turn::Root => {}
            Turn::Ball => {
                self.ia.aa.on += DVec3::splat(self.floor);
                let ia = &self.ia;
                self.spring = Sym::mean(spring);
                let k = self.spring.plus(Sym::splat(self.armature));
                self.dinv = ia.aa.plus(k).inverse();
                let Some(parent) = parent else { return };
                let x = self.dinv.times(&ia.al);
                let less = across(&ia.al, &x);
                let ll = Sym { on: ia.ll.on - less.on, off: ia.ll.off - less.off };
                // `I − A D⁻¹ = K D⁻¹`: `K D⁻¹ A`, `K D⁻¹ B` (`dynamics.rs`, `ball_projected_by`).
                let aa = Sym::mean(&k.times(&self.dinv.times(&ia.aa.whole())));
                parent.ia.add_from(&Inertia { aa, al: k.times(&x), ll }, self.off);
            }
            Turn::Hinge | Turn::Slider | Turn::Weld => {
                let by = self.pass_axis(spring.x_axis.x);
                if let Some(parent) = parent {
                    let up = if by == 0.0 { self.ia } else { self.ia.less(self.u, by) };
                    parent.ia.add_from(&up, self.off);
                }
            }
        }
    }
}

impl Tree {
    /// [`Tree::answer_sprung`] on the tree as it was laid out for the free motion that has just ended; `None` where it was not.
    pub(crate) fn answer_flat(&mut self, springs: &[DMat3]) -> Option<bool> {
        let mut flat = self.flat.0.take().filter(|flat| flat.ended && flat.parts.len() == self.links.len())?;
        let found = flat.answer(springs);
        (flat.answers, flat.joints) = (found, false);
        if found {
            for (l, p) in self.links.iter_mut().zip(&flat.parts) {
                (l.dyn_.u, l.dyn_.dinv) = p.answers();
            }
            self.root_ia_inv = flat.root_inverse;
        }
        self.flat.0 = Some(flat);
        Some(found)
    }
}

impl Flat {
    fn answer(&mut self, springs: &[DMat3]) -> bool {
        for p in &mut self.parts {
            p.ia = Inertia::rigid(p.mass, p.reach, p.own);
        }
        for (i, spring) in springs.iter().enumerate().take(self.parts.len()).rev() {
            let (before, after) = self.parts.split_at_mut(i);
            let Some(part) = after.first_mut() else { return false };
            part.pass_sprung(spring, part.parent.and_then(|p| before.get_mut(p)));
        }
        let Some(root) = self.parts.first().filter(|r| r.turn == Turn::Root) else { return true };
        let ia = &root.ia;
        let Some(inverse) = invert_spatial(&Si { aa: ia.aa.whole(), al: ia.al, ll: ia.ll.whole() }) else {
            return false;
        };
        self.root_inverse = inverse;
        true
    }
}
