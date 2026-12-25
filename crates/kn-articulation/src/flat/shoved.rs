//! What impulses on a tree's links would set going, where its last substep left it laid out (decisions §1621).

use kn_body::Sv;
use kn_math::DVec3;

use super::{Flat, Turn, along};
use crate::Tree;

/// An impulse on a link: the link, the point it acts at, and it.
type Impulse = (usize, DVec3, DVec3);

impl Tree {
    /// Each link's centre and what `impulses`, each a link's, at a point (world), would change its velocity by, the tree free to follow: read off
    /// what the last substep found where it left the tree. `None` where that does not hold: a tree stepped some other way, moved or given
    /// another mass since, or with a damper on a joint, whose armature goes by the step.
    #[must_use]
    pub fn shoved(&self, impulses: impl Iterator<Item = Impulse>) -> Option<Vec<(DVec3, Sv)>> {
        let flat = self.flat.0.as_deref().filter(|f| f.settled && f.parts.len() == self.links.len())?;
        let stands = flat.parts.iter().zip(&self.links).all(|(p, l)| {
            p.damping == 0.0 && (p.pose, p.mass, p.inertia) == (l.pose, l.mass, l.inertia) && !l.dyn_.locked
        });
        if stands { flat.shoved(impulses) } else { None }
    }
}

impl Flat {
    /// [`Tree::shoved`] where the tree stands as it was laid out.
    pub(super) fn shoved(&self, impulses: impl Iterator<Item = Impulse>) -> Option<Vec<(DVec3, Sv)>> {
        // On each link less what pushes it, and at its joint.
        let mut on = vec![(Sv::ZERO, DVec3::ZERO); self.parts.len()];
        for (link, point, by) in impulses {
            let (part, on) = (self.parts.get(link)?, on.get_mut(link)?);
            on.0 -= Sv::force_at(by, point - part.at);
        }
        for (i, part) in self.parts.iter().enumerate().rev() {
            let slot = on.get_mut(i)?;
            slot.1 = -part.onto(slot.0);
            let up = slot.0 + part.pull(part.answer(slot.1, Sv::ZERO));
            if let Some(parent) = part.parent.and_then(|p| on.get_mut(p)) {
                parent.0 += up.shift_force(part.off);
            }
        }
        let mut out: Vec<(DVec3, Sv)> = Vec::with_capacity(self.parts.len());
        for (part, (all, at)) in self.parts.iter().zip(on) {
            // About its joint's point until all are found.
            let under = part.parent.and_then(|p| out.get(p)).map_or(Sv::ZERO, |on| on.1.shift_motion(part.off));
            let dv = if part.turn == Turn::Root {
                -self.root_inverse.mul_motion(all)
            } else {
                under + along(part.turn, part.axis, part.answer(at, under))
            };
            out.push((part.pose.position, dv));
        }
        out.iter_mut().zip(&self.parts).for_each(|(out, part)| out.1 = out.1.shift_motion(part.reach));
        Some(out)
    }
}
