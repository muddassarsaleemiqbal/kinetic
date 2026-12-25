//! A link's articulated inertia about its own joint, by the numbers it has: two symmetric blocks of six and one of nine.
//!
//! About the point its joint turns about, a ball's motion is `(1, 0)` and a hinge's `(a, 0)`, so `Sᵀ Iᴬ S` and `Iᴬ S` are parts of `Iᴬ` as it
//! stands, and what a free ball passes on is a mass alone, with no moment and nothing between the two (Featherstone, *Rigid Body
//! Dynamics Algorithms*, 2008, sections 7.2 and 7.3).

use kn_body::spatial::{crossing, outer};
use kn_body::{Si, Sv};
use kn_math::{DMat3, DVec3};

/// A symmetric matrix: its diagonal, and `(yz, zx, xy)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Sym {
    pub(super) on: DVec3,
    pub(super) off: DVec3,
}

impl Sym {
    /// `x 1`.
    pub(super) const fn splat(x: f64) -> Self {
        Self { on: DVec3::splat(x), off: DVec3::ZERO }
    }

    /// `R diag(i) Rᵀ`, `r` the columns of `R`.
    pub(super) fn turned(r: &DMat3, i: DVec3) -> Self {
        let (a, b, c) = (r.x_axis * i.x, r.y_axis * i.y, r.z_axis * i.z);
        let off = |u: DVec3, v: DVec3| DVec3::new(u.y * v.z, u.z * v.x, u.x * v.y);
        Self {
            on: a * r.x_axis + b * r.y_axis + c * r.z_axis,
            off: off(a, r.x_axis) + off(b, r.y_axis) + off(c, r.z_axis),
        }
    }

    /// `m (r² 1 − r rᵀ)`: a mass `m` at `r`.
    pub(super) fn of_point(m: f64, r: DVec3) -> Self {
        let (q, mr) = (r * r, r * m);
        Self {
            on: DVec3::new(q.y + q.z, q.z + q.x, q.x + q.y) * m,
            off: DVec3::new(-mr.y * r.z, -mr.z * r.x, -mr.x * r.y),
        }
    }

    pub(super) fn mul(&self, v: DVec3) -> DVec3 {
        let (o, d) = (self.off, self.on);
        DVec3::new(
            d.x * v.x + o.z * v.y + o.y * v.z,
            o.z * v.x + d.y * v.y + o.x * v.z,
            o.y * v.x + o.x * v.y + d.z * v.z,
        )
    }

    /// Its product with each column of `m`.
    pub(super) fn times(&self, m: &DMat3) -> DMat3 {
        DMat3::from_cols(self.mul(m.x_axis), self.mul(m.y_axis), self.mul(m.z_axis))
    }

    pub(super) fn plus(self, o: Self) -> Self {
        Self { on: self.on + o.on, off: self.off + o.off }
    }

    pub(super) fn trace(&self) -> f64 {
        self.on.x + self.on.y + self.on.z
    }

    /// The whole matrix.
    pub(super) fn whole(&self) -> DMat3 {
        let (d, o) = (self.on, self.off);
        DMat3::from_cols(DVec3::new(d.x, o.z, o.y), DVec3::new(o.z, d.y, o.x), DVec3::new(o.y, o.x, d.z))
    }

    /// The mean of a matrix and its transpose.
    pub(super) fn mean(m: &DMat3) -> Self {
        let (x, y, z) = (m.x_axis, m.y_axis, m.z_axis);
        Self { on: DVec3::new(x.x, y.y, z.z), off: DVec3::new(z.y + y.z, x.z + z.x, y.x + x.y) * 0.5 }
    }

    /// Its inverse by cofactors, or nought where it has none (`kn_body::spatial::inverse`).
    pub(super) fn inverse(&self) -> Self {
        let (d, o) = (self.on, self.off);
        let on = DVec3::new(d.y * d.z - o.x * o.x, d.z * d.x - o.y * o.y, d.x * d.y - o.z * o.z);
        let off = DVec3::new(o.y * o.z - d.x * o.x, o.z * o.x - d.y * o.y, o.x * o.y - d.z * o.z);
        let det = d.x * on.x + o.z * off.z + o.y * off.y;
        let by = 1.0 / det;
        if !(det.is_finite() && det.abs() > f64::MIN_POSITIVE && by.is_finite()) {
            return Self::default();
        }
        Self { on: on * by, off: off * by }
    }
}

/// An articulated inertia `[[aa, al], [alᵀ, ll]]`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Inertia {
    pub(super) aa: Sym,
    pub(super) al: DMat3,
    pub(super) ll: Sym,
}

/// `aᵀ x`, `a` and `x` such that the answer is symmetric.
pub(super) fn across(a: &DMat3, x: &DMat3) -> Sym {
    Sym {
        on: DVec3::new(a.x_axis.dot(x.x_axis), a.y_axis.dot(x.y_axis), a.z_axis.dot(x.z_axis)),
        off: DVec3::new(a.y_axis.dot(x.z_axis), a.z_axis.dot(x.x_axis), a.x_axis.dot(x.y_axis)),
    }
}

/// `m [d]×ᵀ + (m [d]×ᵀ)ᵀ`.
fn both(m: &DMat3, d: DVec3) -> Sym {
    // `m [d]×ᵀ`'s rows are `d` crossed with those of `m`.
    let (x, y, z) = (m.x_axis, m.y_axis, m.z_axis);
    let row = |a: f64, b: f64, c: f64| d.cross(DVec3::new(a, b, c));
    let (r0, r1, r2) = (row(x.x, y.x, z.x), row(x.y, y.y, z.y), row(x.z, y.z, z.z));
    Sym { on: DVec3::new(r0.x, r1.y, r2.z) * 2.0, off: DVec3::new(r1.z + r2.y, r2.x + r0.z, r0.y + r1.x) }
}

impl Inertia {
    /// None.
    pub(super) const ZERO: Self = Self { aa: Sym::splat(0.0), al: DMat3::ZERO, ll: Sym::splat(0.0) };

    /// A mass `m` whose centre is at `r` and whose inertia about it is `about`.
    pub(super) fn rigid(m: f64, r: DVec3, about: Sym) -> Self {
        let l = r * m;
        let al = DMat3::from_cols(DVec3::new(0.0, l.z, -l.y), DVec3::new(-l.z, 0.0, l.x), DVec3::new(l.y, -l.x, 0.0));
        Self { aa: about.plus(Sym::of_point(m, r)), al, ll: Sym::splat(m) }
    }

    pub(super) fn mul(&self, v: Sv) -> Sv {
        let al = &self.al;
        let onto = DVec3::new(al.x_axis.dot(v.ang), al.y_axis.dot(v.ang), al.z_axis.dot(v.ang));
        Sv::new(self.aa.mul(v.ang) + *al * v.lin, onto + self.ll.mul(v.lin))
    }

    /// Adds `other`, given about the point `d` away from this one's.
    pub(super) fn add_from(&mut self, other: &Self, d: DVec3) {
        let half = crossing(d, &other.ll.whole());
        self.aa = self.aa.plus(other.aa).plus(both(&(other.al + half * 0.5), d));
        self.al += other.al + half;
        self.ll = self.ll.plus(other.ll);
    }

    /// Adds a mass by direction, `ll` at the point `d` away from this one's, as a free ball passes on.
    pub(super) fn add_mass(&mut self, ll: &Sym, d: DVec3) {
        let al = crossing(d, &ll.whole());
        self.aa = self.aa.plus(both(&(al * 0.5), d));
        self.al += al;
        self.ll = self.ll.plus(*ll);
    }

    /// `self − u uᵀ by`.
    pub(super) fn less(&self, u: Sv, by: f64) -> Self {
        let (a, l) = (u.ang * by, u.lin * by);
        let off = |u: DVec3, v: DVec3| DVec3::new(u.y * v.z, u.z * v.x, u.x * v.y);
        let sym = |s: &Sym, u: DVec3, by: DVec3| Sym { on: s.on - u * by, off: s.off - off(by, u) };
        Self { aa: sym(&self.aa, u.ang, a), al: self.al - outer(a, u.lin), ll: sym(&self.ll, u.lin, l) }
    }

    /// Given about the point `d` away from another, about that one.
    pub(super) fn about(&self, d: DVec3) -> Si {
        let mut there = Self::ZERO;
        there.add_from(self, d);
        Si { aa: there.aa.whole(), al: there.al, ll: there.ll.whole() }
    }
}
