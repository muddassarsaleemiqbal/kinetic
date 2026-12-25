//! Each link's operational-space inverse inertia `Ω`: its velocity change per unit spatial impulse at its reference
//! point, the other links free to respond (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 10.2; its
//! recursion over a tree in one outward pass, Kreutz-Delgado, Jain and Rodriguez, "Recursive formulation of
//! operational space control", *IJRR* 11(4), 1992).
//!
//! From the impulse response the solver uses (`sparse.rs`): an impulse `f` at a child `c` reaches its parent `p` as
//! `X P_c f`, `P_c = 1 − U_c D_c⁻¹ S_cᵀ` and `X` the shift of a force to the parent's reference point; the parent's
//! velocity changes by `Ω_p X P_c f`; the child's changes by that velocity brought out to it, less its joint's share,
//! `Q_c = 1 − S_c D_c⁻¹ U_cᵀ = P_cᵀ`, plus its own joint's answer to the impulse:
//!
//! `Ω_c = Q_c Xᵀ Ω_p X Q_cᵀ + S_c D_c⁻¹ S_cᵀ`,
//!
//! from a free root's inverse articulated inertia, or nothing behind a joint to the world. It reuses the substep's
//! articulated quantities, as the impulse response does, so `Ω_c f` is the response's own answer at `c` to an impulse
//! there, to rounding, at a fixed cost a link instead of a pass along its path to the root. A row whose only moving
//! side is one link (a wheel's contact with the ground) then has its effective mass `1 / (jᵀ Ω j)` in a product, and
//! a run of such rows can be solved against the link alone with one push up the tree for the run (`kn-constraint`).

use kn_body::Sv;
use kn_math::DVec3;

use super::{Parent, Tree};

/// What `of` makes of the unit spatial impulses: a unit torque about x, y and z, then a unit force along x, y and z. Written out: an
/// array's `map` carries each column to and fro through memory, a third of the whole pass.
#[inline]
fn columns(of: impl Fn(Sv) -> Sv) -> [Sv; 6] {
    [
        of(Sv::new(DVec3::X, DVec3::ZERO)),
        of(Sv::new(DVec3::Y, DVec3::ZERO)),
        of(Sv::new(DVec3::Z, DVec3::ZERO)),
        of(Sv::new(DVec3::ZERO, DVec3::X)),
        of(Sv::new(DVec3::ZERO, DVec3::Y)),
        of(Sv::new(DVec3::ZERO, DVec3::Z)),
    ]
}

/// `Ω f` for `Ω` given as its six columns.
fn product(omega: &[Sv; 6], f: Sv) -> Sv {
    let [a, b, c, d, e, g] = *omega;
    a * f.ang.x + b * f.ang.y + c * f.ang.z + d * f.lin.x + e * f.lin.y + g * f.lin.z
}

impl Tree {
    /// Every link's `Ω` from the substep's articulated quantities, in one outward pass (see the module). A lone
    /// body's is its inverse inertia, its whole response.
    pub fn compute_omega(&mut self) {
        if self.omega_flat() {
            return;
        }
        let root = self.root_ia_inv;
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let dy = &link.dyn_;
            // The link's own joint's answer, `S D⁻¹ Sᵀ f`.
            let own = |f: Sv| dy.s_mul(dy.d_solve(dy.s_onto(f)));
            // A bushing's slide, between its ball and the parent (`slide.rs`): the frame between them has `Ω` of its own,
            // `Q_t Xᵀ Ω_p X P_t + S_t D_t⁻¹ S_tᵀ` (none behind it to the world but its own), and the ball's recursion
            // runs from that frame's.
            let slide = link.slide.as_deref();
            let omega = match (link.parent, slide) {
                (Parent::Free, _) => columns(|f| root.mul_motion(f)),
                (Parent::World(_), None) => columns(own),
                (Parent::World(_), Some(sl)) => columns(|f| {
                    let mid = sl.own(f - dy.u_mul(dy.d_solve(dy.s_onto(f))));
                    mid - dy.s_mul(dy.d_solve(dy.u_onto(mid))) + own(f)
                }),
                (Parent::Link(p), _) => {
                    let Some(parent) = self.links.get(p) else { continue };
                    let (theirs, d) = (&parent.dyn_.omega, dy.at - parent.dyn_.at);
                    columns(|f| {
                        let up = f - dy.u_mul(dy.d_solve(dy.s_onto(f)));
                        let (up, own_slide) = match slide {
                            Some(sl) => (sl.pass_in(up, DVec3::ZERO).0, Some(sl.own(up))),
                            None => (up, None),
                        };
                        let back = product(theirs, up.shift_force(d)).shift_motion(d);
                        let back = match (slide, own_slide) {
                            (Some(sl), Some(o)) => sl.pass_out(back, DVec3::ZERO).0 + o,
                            _ => back,
                        };
                        back - dy.s_mul(dy.d_solve(dy.u_onto(back))) + own(f)
                    })
                }
            };
            if let Some(l) = self.links.get_mut(i) {
                l.dyn_.omega = omega;
            }
        }
    }

    /// Link `k`'s response to a spatial impulse `f` at its reference point (its centre of mass) were it a free body,
    /// `fᵀ M⁻¹ f = |f_lin|² / m + Σ (Rᵀ f_ang)ᵢ² / Iᵢ`: the scale of `fᵀ Ω_k f`, which the rest of the tree can only
    /// lessen. A row's response far below it is rounding in a blocked direction (`kn-constraint`, `row_mass`).
    #[must_use]
    pub fn free_response(&self, k: usize, f: Sv) -> f64 {
        let Some(l) = self.links.get(k) else { return 0.0 };
        let inv = |m: f64| if m > 0.0 { 1.0 / m } else { 0.0 };
        let a = l.pose.rotation.inverse() * f.ang;
        a.x * a.x * inv(l.inertia.x)
            + a.y * a.y * inv(l.inertia.y)
            + a.z * a.z * inv(l.inertia.z)
            + f.lin.length_squared() * inv(l.mass)
    }

    /// Link `k`'s velocity change for a spatial impulse `f` at its reference point, the tree's other links free to
    /// respond: `Ω_k f`, from the last [`Tree::compute_omega`].
    #[must_use]
    pub fn omega_mul(&self, k: usize, f: Sv) -> Sv {
        self.links.get(k).map_or(Sv::ZERO, |l| product(&l.dyn_.omega, f))
    }
}
