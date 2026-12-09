//! Spatial (6-D) vector algebra for rigid-body dynamics, after Featherstone, *Rigid Body Dynamics Algorithms*
//! (Springer, 2008), chapter 2.
//!
//! Spatial quantities are in world axes about a point `O` held fixed in the world for the instant (the "absolute"
//! formulation, RBDA section 2.15). Each link uses its own `O`, its centre of mass, so lever arms stay the size of a
//! link: one far origin for a long chain cancels catastrophically when a ball joint's twist inertia is small. Moving
//! between links is then a pure shift of the reference point (RBDA eq. 2.24 with no rotation). A motion vector is
//! `(ω, v)`: the angular velocity and the velocity of the body-fixed point passing through `O`. A force vector is
//! `(n, f)`: the moment about `O` and the force.

use core::ops::{Add, AddAssign, Mul, Neg, Sub, SubAssign};
use kn_math::{DMat3, DVec3};

/// A spatial motion or force vector: angular part first.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Sv {
    /// Angular part: ω for motion, the moment n for force.
    pub(crate) ang: DVec3,
    /// Linear part: v for motion, the force f for force.
    pub(crate) lin: DVec3,
}

impl Sv {
    pub(crate) const ZERO: Self = Self { ang: DVec3::ZERO, lin: DVec3::ZERO };

    pub(crate) const fn new(ang: DVec3, lin: DVec3) -> Self {
        Self { ang, lin }
    }

    /// The scalar product of a motion and a force vector (power, or a row of `Sᵀ f`).
    pub(crate) fn dot(self, other: Self) -> f64 {
        self.ang.dot(other.ang) + self.lin.dot(other.lin)
    }

    /// Motion cross motion, `self ×ₘ m` (RBDA eq. 2.31).
    pub(crate) fn cross_motion(self, m: Self) -> Self {
        Self { ang: self.ang.cross(m.ang), lin: self.ang.cross(m.lin) + self.lin.cross(m.ang) }
    }

    /// Motion cross force, `self ×* f` (RBDA eq. 2.32).
    pub(crate) fn cross_force(self, f: Self) -> Self {
        Self { ang: self.ang.cross(f.ang) + self.lin.cross(f.lin), lin: self.ang.cross(f.lin) }
    }

    /// The velocity of the body point at `p` (relative to `O`) for this motion vector.
    pub(crate) fn point_velocity(self, p: DVec3) -> DVec3 {
        self.lin + self.ang.cross(p)
    }

    /// This motion vector about the point `d` away from `O` (`d` = new point − `O`).
    pub(crate) fn shift_motion(self, d: DVec3) -> Self {
        Self { ang: self.ang, lin: self.point_velocity(d) }
    }

    /// This force vector, given about the point `d` away from a point `A`, about `A` (`n_A = n + d × f`).
    pub(crate) fn shift_force(self, d: DVec3) -> Self {
        Self { ang: self.ang + d.cross(self.lin), lin: self.lin }
    }

    /// A pure force `f` through the point `p` (relative to `O`), as a force vector about `O`.
    pub(crate) fn force_at(f: DVec3, p: DVec3) -> Self {
        Self { ang: p.cross(f), lin: f }
    }
}

impl Add for Sv {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self { ang: self.ang + o.ang, lin: self.lin + o.lin }
    }
}
impl Sub for Sv {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self { ang: self.ang - o.ang, lin: self.lin - o.lin }
    }
}
impl Neg for Sv {
    type Output = Self;
    fn neg(self) -> Self {
        Self { ang: -self.ang, lin: -self.lin }
    }
}
impl Mul<f64> for Sv {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        Self { ang: self.ang * s, lin: self.lin * s }
    }
}
impl AddAssign for Sv {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl SubAssign for Sv {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

/// The skew matrix `[a]×`, so that `[a]× b = a × b`.
pub(crate) fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, a.z, -a.y), DVec3::new(-a.z, 0.0, a.x), DVec3::new(a.y, -a.x, 0.0))
}

/// A symmetric spatial inertia `[[aa, al], [alᵀ, ll]]`, mapping motion to force (rigid or articulated).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Si {
    pub(crate) aa: DMat3,
    pub(crate) al: DMat3,
    pub(crate) ll: DMat3,
}

impl Si {
    pub(crate) const ZERO: Self = Self { aa: DMat3::ZERO, al: DMat3::ZERO, ll: DMat3::ZERO };

    /// A rigid body of mass `m` and world-axes central inertia `ic`, its centre of mass at `c` relative to `O`
    /// (RBDA eq. 2.63).
    pub(crate) fn rigid(m: f64, c: DVec3, ic: DMat3) -> Self {
        let cx = skew(c);
        Self { aa: ic - cx * cx * m, al: cx * m, ll: DMat3::IDENTITY * m }
    }

    /// This inertia, given about the point `d` away from a point `A`, about `A`: `X* I X` with the shifts above,
    /// `[[A − B D + D Bᵀ − D C D, B + D C], [·, C]]` for `D = [d]×` (RBDA eq. 2.66).
    pub(crate) fn shift(&self, d: DVec3) -> Self {
        let dx = skew(d);
        Self {
            aa: self.aa - self.al * dx + dx * self.al.transpose() - dx * self.ll * dx,
            al: self.al + dx * self.ll,
            ll: self.ll,
        }
    }

    /// `I v`: the force (momentum) for a motion.
    pub(crate) fn mul_motion(&self, v: Sv) -> Sv {
        Sv { ang: self.aa * v.ang + self.al * v.lin, lin: self.al.transpose() * v.ang + self.ll * v.lin }
    }

    /// `I - u uᵀ s` for a force vector `u` and a scalar `s` (the rank-one update of the articulated-body inertia).
    pub(crate) fn sub_outer(&self, a: Sv, b: Sv, s: f64) -> Self {
        Self {
            aa: self.aa - outer(a.ang, b.ang) * s,
            al: self.al - outer(a.ang, b.lin) * s,
            ll: self.ll - outer(a.lin, b.lin) * s,
        }
    }
}

impl Add for Si {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self { aa: self.aa + o.aa, al: self.al + o.al, ll: self.ll + o.ll }
    }
}
impl AddAssign for Si {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

/// `a bᵀ`.
pub(crate) fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The inverse of a 3×3 matrix, or `None` when it is singular or not finite.
pub(crate) fn inverse(m: DMat3) -> Option<DMat3> {
    let det = m.determinant();
    if !det.is_finite() || det.abs() <= f64::MIN_POSITIVE {
        return None;
    }
    let inv = m.inverse();
    inv.is_finite().then_some(inv)
}
