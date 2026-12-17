//! Each joint's transmitted force, `f = Iᴬ a + pᴬ` (Featherstone, *Rigid Body Dynamics Algorithms*, 2008,
//! section 7.3), for the joint-load readout.

use kn_body::Sv;

use crate::dynamics::{u_mul, ut};
use crate::{Parent, Tree};

impl Tree {
    /// Re-runs the bias and acceleration passes with the substep's constraint impulses as forces and stores each
    /// joint's transmitted force in the link's `dv` scratch.
    pub fn transmitted_forces(&mut self, h: f64) {
        for l in &mut self.links {
            l.dyn_.sp = l.dyn_.pa1 - l.dyn_.impulse * (1.0 / h);
        }
        for i in (0..self.links.len()).rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            let (parent, at) = (link.parent, link.dyn_.at);
            let dy = &mut link.dyn_;
            dy.su = dy.tau + dy.joint_impulse * (1.0 / h) - ut(&dy.s, dy.sp);
            let projected_c = dy.ia.mul_motion(dy.c) - u_mul(&dy.u, dy.dinv * ut(&dy.u, dy.c));
            let up = dy.sp + projected_c + u_mul(&dy.u, dy.dinv * dy.su);
            // A bushing's slide, with its springs' and dampers' force (`slide.rs`).
            let up = match link.slide.as_deref_mut() {
                Some(slide) => {
                    let (up, u) = slide.pass_in(up, slide.tau);
                    slide.su = u;
                    up
                }
                None => up,
            };
            if let Parent::Link(p) = parent
                && let Some(pl) = self.links.get_mut(p)
            {
                pl.dyn_.sp += up.shift_force(at - pl.dyn_.at);
            }
        }
        let a_root = match self.links.first() {
            Some(r) if r.parent == Parent::Free => -self.root_ia_inv.mul_motion(r.dyn_.sp),
            _ => Sv::ZERO,
        };
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let a_parent = match link.parent {
                Parent::Free => a_root,
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.dyn_.a.shift_motion(link.dyn_.at - l.dyn_.at))
                }
            };
            let Some(l) = self.links.get_mut(i) else { continue };
            let a_parent = l.slide.as_ref().map_or(a_parent, |s| s.pass_out(a_parent, s.su).0);
            let dy = &mut l.dyn_;
            if l.parent == Parent::Free {
                dy.a = a_root;
            } else {
                let a1 = a_parent + dy.c;
                dy.a = a1 + u_mul(&dy.s, dy.dinv * (dy.su - ut(&dy.u, a1)));
            }
            dy.dv = dy.ia.mul_motion(dy.a) + dy.sp;
        }
    }
}
