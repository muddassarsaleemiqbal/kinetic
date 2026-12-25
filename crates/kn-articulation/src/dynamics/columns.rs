//! What a joint's motion subspace does to a motion and a force, by the kind of its columns.
//!
//! A tree's passes multiply by `S` and `U = Iᴬ S` at every link and stage. Written out for three columns of six numbers each,
//! most of those products are by nought or one: a hinge or a slider has one column, and a ball's are `(eₖ, p × eₖ)`, the world's
//! axes about its anchor `p`, so `S x = (x, p × x)`, `Sᵀ f = n − p × f` and `U` is the link's inertia shifted half way to the
//! anchor, `(A + B P, Bᵀ + C P)` with `P = [p]×`. Each is the sum the columns give, to the bit, its noughts left out (Featherstone,
//! *Rigid Body Dynamics Algorithms*, 2008, sections 4.4 and 7.2, on what a joint's own frame saves).

use super::{ball_anchor, ut};
use crate::LinkDynamics;
use kn_body::spatial::crossed;
use kn_body::{Si, Sv};
use kn_math::DVec3;

/// `S x` for the subspace `s` of `n` columns.
pub(super) fn along(s: &[Sv; 3], n: usize, x: DVec3) -> Sv {
    match n {
        0 => Sv::ZERO,
        1 => s[0] * x.x,
        _ => Sv::new(x, ball_anchor(s).cross(x)),
    }
}

/// `Sᵀ f`.
pub(super) fn onto(s: &[Sv; 3], n: usize, f: Sv) -> DVec3 {
    match n {
        0 => DVec3::ZERO,
        1 => DVec3::new(s[0].dot(f), 0.0, 0.0),
        _ => f.ang - ball_anchor(s).cross(f.lin),
    }
}

/// A ball's `U`, from the link's inertia `ia` and the first half of its shift to the anchor `p`, `aa = A + B P`.
pub(super) fn ball_forces(ia: &Si, aa: kn_math::DMat3, p: DVec3) -> [Sv; 3] {
    let lin = ia.al.transpose() + crossed(&ia.ll, p);
    [Sv::new(aa.x_axis, lin.x_axis), Sv::new(aa.y_axis, lin.y_axis), Sv::new(aa.z_axis, lin.z_axis)]
}

impl LinkDynamics {
    /// `U x`.
    #[must_use]
    pub fn u_mul(&self, x: DVec3) -> Sv {
        match self.n {
            0 => Sv::ZERO,
            1 => self.u[0] * x.x,
            _ => super::u_mul(&self.u, x),
        }
    }

    /// `Uᵀ m`.
    #[must_use]
    pub fn u_onto(&self, m: Sv) -> DVec3 {
        match self.n {
            0 => DVec3::ZERO,
            1 => DVec3::new(self.u[0].dot(m), 0.0, 0.0),
            _ => ut(&self.u, m),
        }
    }

    /// `S x`.
    #[must_use]
    pub fn s_mul(&self, x: DVec3) -> Sv {
        along(&self.s, self.n, x)
    }

    /// `Sᵀ f`.
    #[must_use]
    pub fn s_onto(&self, f: Sv) -> DVec3 {
        onto(&self.s, self.n, f)
    }

    /// `D⁻¹ x`, the first number of `x` alone counted for a joint of one freedom.
    #[must_use]
    pub fn d_solve(&self, x: DVec3) -> DVec3 {
        if self.n == 1 { DVec3::new(self.dinv.x_axis.x * x.x, 0.0, 0.0) } else { self.dinv * x }
    }
}

#[cfg(test)]
mod tests {
    use super::{along, onto};
    use crate::JointKind;
    use crate::dynamics::{u_mul, ut};
    use crate::kinematics::subspace;
    use kn_body::spatial::skew;
    use kn_body::{Pose, Si, Sv};
    use kn_math::{DMat3, DQuat, DVec3};

    #[test]
    fn a_joints_own_columns_give_the_whole_sums_to_the_bit() {
        let frame = Pose::new(DVec3::new(0.3, -1.7, 0.21), DQuat::from_rotation_y(0.7) * DQuat::from_rotation_z(0.4));
        let (x, f) = (DVec3::new(1.3, -0.7, 2.9), Sv::new(DVec3::new(0.11, 7.3, -2.3), DVec3::new(-31.7, 4.1, 0.9)));
        let kinds =
            [JointKind::Fixed, JointKind::Hinge { limits: None }, JointKind::Slider { limits: None }, JointKind::Ball];
        for kind in kinds {
            let (s, n) = subspace(kind, frame, DVec3::new(0.9, 0.4, -0.35));
            assert_eq!(along(&s, n, x), u_mul(&s, x), "{kind:?}");
            assert_eq!(onto(&s, n, f), ut(&s, f), "{kind:?}");
        }
        let turned = DMat3::from_quat(frame.rotation);
        let inertia = Si { aa: turned * 3.7, al: skew(f.lin) + turned * 0.3, ll: DMat3::from_diagonal(f.ang) };
        let dx = skew(x);
        let whole = inertia.aa - inertia.al * dx + dx * inertia.al.transpose() - dx * inertia.ll * dx;
        assert_eq!(inertia.shift(x), Si { aa: whole, al: inertia.al + dx * inertia.ll, ll: inertia.ll });
    }
}
