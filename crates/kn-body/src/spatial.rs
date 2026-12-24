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
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sv {
    /// Angular part: ω for motion, the moment n for force.
    pub ang: DVec3,
    /// Linear part: v for motion, the force f for force.
    pub lin: DVec3,
}

impl Sv {
    /// Zero.
    pub const ZERO: Self = Self { ang: DVec3::ZERO, lin: DVec3::ZERO };

    /// A vector from its angular and linear parts.
    #[inline]
    pub const fn new(ang: DVec3, lin: DVec3) -> Self {
        Self { ang, lin }
    }

    /// The scalar product of a motion and a force vector (power, or a row of `Sᵀ f`).
    #[inline]
    pub fn dot(self, other: Self) -> f64 {
        self.ang.dot(other.ang) + self.lin.dot(other.lin)
    }

    /// Motion cross motion, `self ×ₘ m` (RBDA eq. 2.31).
    #[inline]
    pub fn cross_motion(self, m: Self) -> Self {
        Self { ang: self.ang.cross(m.ang), lin: self.ang.cross(m.lin) + self.lin.cross(m.ang) }
    }

    /// Motion cross force, `self ×* f` (RBDA eq. 2.32).
    #[inline]
    pub fn cross_force(self, f: Self) -> Self {
        Self { ang: self.ang.cross(f.ang) + self.lin.cross(f.lin), lin: self.ang.cross(f.lin) }
    }

    /// The velocity of the body point at `p` (relative to `O`) for this motion vector.
    #[inline]
    pub fn point_velocity(self, p: DVec3) -> DVec3 {
        self.lin + self.ang.cross(p)
    }

    /// This motion vector about the point `d` away from `O` (`d` = new point − `O`).
    #[inline]
    pub fn shift_motion(self, d: DVec3) -> Self {
        Self { ang: self.ang, lin: self.point_velocity(d) }
    }

    /// This force vector, given about the point `d` away from a point `A`, about `A` (`n_A = n + d × f`).
    #[inline]
    pub fn shift_force(self, d: DVec3) -> Self {
        Self { ang: self.ang + d.cross(self.lin), lin: self.lin }
    }

    /// A pure force `f` through the point `p` (relative to `O`), as a force vector about `O`.
    #[inline]
    pub fn force_at(f: DVec3, p: DVec3) -> Self {
        Self { ang: p.cross(f), lin: f }
    }
}

impl Add for Sv {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self {
        Self { ang: self.ang + o.ang, lin: self.lin + o.lin }
    }
}
impl Sub for Sv {
    type Output = Self;
    #[inline]
    fn sub(self, o: Self) -> Self {
        Self { ang: self.ang - o.ang, lin: self.lin - o.lin }
    }
}
impl Neg for Sv {
    type Output = Self;
    #[inline]
    fn neg(self) -> Self {
        Self { ang: -self.ang, lin: -self.lin }
    }
}
impl Mul<f64> for Sv {
    type Output = Self;
    #[inline]
    fn mul(self, s: f64) -> Self {
        Self { ang: self.ang * s, lin: self.lin * s }
    }
}
impl AddAssign for Sv {
    #[inline]
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}
impl SubAssign for Sv {
    #[inline]
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

/// The skew matrix `[a]×`, so that `[a]× b = a × b`.
#[inline]
pub fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, a.z, -a.y), DVec3::new(-a.z, 0.0, a.x), DVec3::new(a.y, -a.x, 0.0))
}

/// A symmetric spatial inertia `[[aa, al], [alᵀ, ll]]`, mapping motion to force (rigid or articulated).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Si {
    /// The angular-angular block.
    pub aa: DMat3,
    /// The angular-linear block.
    pub al: DMat3,
    /// The linear-linear block.
    pub ll: DMat3,
}

impl Si {
    /// Zero.
    pub const ZERO: Self = Self { aa: DMat3::ZERO, al: DMat3::ZERO, ll: DMat3::ZERO };

    /// A rigid body of mass `m` and world-axes central inertia `ic`, its centre of mass at `c` relative to `O`
    /// (RBDA eq. 2.63).
    #[inline]
    pub fn rigid(m: f64, c: DVec3, ic: DMat3) -> Self {
        let cx = skew(c);
        Self { aa: ic - cx * cx * m, al: cx * m, ll: DMat3::IDENTITY * m }
    }

    /// This inertia, given about the point `d` away from a point `A`, about `A`: `X* I X` with the shifts above,
    /// `[[A − B D + D Bᵀ − D C D, B + D C], [·, C]]` for `D = [d]×` (RBDA eq. 2.66), its products taken as cross products,
    /// without the noughts on `D`'s diagonal.
    #[inline]
    pub fn shift(&self, d: DVec3) -> Self {
        let dc = crossing(d, &self.ll);
        let aa = self.aa - crossed(&self.al, d) + crossing(d, &self.al.transpose()) - crossed(&dc, d);
        Self { aa, al: self.al + dc, ll: self.ll }
    }

    /// This inertia, given in a frame turned by `r` from world axes, in world axes: `R I Rᵀ` in each block.
    #[inline]
    #[must_use]
    pub fn rotated(&self, r: DMat3) -> Self {
        let rt = r.transpose();
        Self { aa: r * self.aa * rt, al: r * self.al * rt, ll: r * self.ll * rt }
    }

    /// Each block times `s`.
    #[inline]
    #[must_use]
    pub fn scaled(&self, s: f64) -> Self {
        Self { aa: self.aa * s, al: self.al * s, ll: self.ll * s }
    }

    /// Whether every number of it is nought.
    #[inline]
    #[must_use]
    pub fn is_zero(&self) -> bool {
        // All their bits together, but for the sign's: nought either way it is signed.
        let bits = |m: &DMat3| m.to_cols_array().iter().fold(0, |all, x| all | x.to_bits());
        (bits(&self.aa) | bits(&self.al) | bits(&self.ll)) << 1 == 0
    }

    /// `I v`: the force (momentum) for a motion.
    #[inline]
    pub fn mul_motion(&self, v: Sv) -> Sv {
        Sv { ang: self.aa * v.ang + self.al * v.lin, lin: self.al.transpose() * v.ang + self.ll * v.lin }
    }

    /// `I - u uᵀ s` for a force vector `u` and a scalar `s` (the rank-one update of the articulated-body inertia).
    #[inline]
    pub fn sub_outer(&self, a: Sv, b: Sv, s: f64) -> Self {
        Self {
            aa: self.aa - outer(a.ang, b.ang) * s,
            al: self.al - outer(a.ang, b.lin) * s,
            ll: self.ll - outer(a.lin, b.lin) * s,
        }
    }
}

impl Add for Si {
    type Output = Self;
    #[inline]
    fn add(self, o: Self) -> Self {
        Self { aa: self.aa + o.aa, al: self.al + o.al, ll: self.ll + o.ll }
    }
}
impl AddAssign for Si {
    #[inline]
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

/// `M [d]×`, a matrix on a cross product's, by its columns.
#[inline]
pub fn crossed(m: &DMat3, d: DVec3) -> DMat3 {
    DMat3::from_cols(m.y_axis * d.z - m.z_axis * d.y, m.z_axis * d.x - m.x_axis * d.z, m.x_axis * d.y - m.y_axis * d.x)
}

/// `[d]× M`, a cross product a column.
#[inline]
pub fn crossing(d: DVec3, m: &DMat3) -> DMat3 {
    DMat3::from_cols(d.cross(m.x_axis), d.cross(m.y_axis), d.cross(m.z_axis))
}

/// `a bᵀ`.
#[inline]
pub fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The inverse of a 3×3 matrix, or `None` when it is singular or not finite.
#[inline]
pub fn inverse(m: DMat3) -> Option<DMat3> {
    // By cofactors, the determinant from the first of them.
    let (yz, zx, xy) = (m.y_axis.cross(m.z_axis), m.z_axis.cross(m.x_axis), m.x_axis.cross(m.y_axis));
    let det = m.x_axis.dot(yz);
    if !det.is_finite() || det.abs() <= f64::MIN_POSITIVE {
        return None;
    }
    let by = 1.0 / det;
    let inv = DMat3::from_cols(yz * by, zx * by, xy * by).transpose();
    inv.is_finite().then_some(inv)
}
