//! Four lanes of `f64` worked in step: two 128-bit vector registers (NEON on the M4, SSE2 elsewhere), through the
//! `wide` crate's portable vectors, so this crate stays safe Rust.
//!
//! The packed solver works four constraints of one colour at once, one a lane, as Box2D v3 solves its contacts in
//! wide lanes (Catto, "Solver2D", 2024, and "SIMD Matters", 2024). Every operation is IEEE 754 arithmetic, a
//! comparison or a bit select, never a fused multiply-add or an approximation, so a lane gives the same bits on
//! every machine; [`Wide::max`] is exactly `kn_math::det`'s, signed zeros and NaN included.

use core::ops::{Add, Mul, Neg, Sub};

use kn_math::DVec3;
use wide::f64x2;

/// Lanes worked at once.
pub(crate) const LANES: usize = 4;

/// Two `f64`s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Wide(f64x2, f64x2);

/// A lane mask: each lane all ones (set) or all zeros.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Mask(f64x2, f64x2);

impl Mask {
    /// Lanes set in both.
    #[inline(always)]
    pub(crate) fn and(self, o: Self) -> Self {
        Self(self.0 & o.0, self.1 & o.1)
    }

    /// Whether any lane is set.
    #[inline(always)]
    pub(crate) fn any(self) -> bool {
        (self.0 | self.1).any()
    }

    /// Lanes set in either.
    #[inline(always)]
    pub(crate) fn or(self, o: Self) -> Self {
        Self(self.0 | o.0, self.1 | o.1)
    }

    /// The lanes not set.
    #[inline(always)]
    pub(crate) fn not(self) -> Self {
        let on = f64x2::new([f64::from_bits(u64::MAX); 2]);
        Self(self.0 ^ on, self.1 ^ on)
    }

    /// Whether lane `i` is set (none past the last lane).
    #[inline(always)]
    pub(crate) fn lane(&self, i: usize) -> bool {
        let ([a, b], [c, d]) = (self.0.to_array(), self.1.to_array());
        [a, b, c, d].get(i).is_some_and(|x| x.to_bits() != 0)
    }

    /// How many lanes are set.
    #[inline(always)]
    pub(crate) fn count(&self) -> u64 {
        (0..LANES).map(|i| u64::from(self.lane(i))).sum()
    }

    /// A mask from each lane's flag.
    #[inline(always)]
    pub(crate) fn from_flags(flags: [bool; LANES]) -> Self {
        let on = f64::from_bits(u64::MAX);
        let [a, b, c, d] = flags.map(|f| if f { on } else { 0.0 });
        Self(f64x2::new([a, b]), f64x2::new([c, d]))
    }
}

impl Wide {
    pub(crate) const ZERO: Self = Self(f64x2::ZERO, f64x2::ZERO);

    /// Every lane `x`.
    #[inline(always)]
    pub(crate) fn splat(x: f64) -> Self {
        // `[x; 2]` (and `f64x2::splat`, which is that) with `x` known only at run time became a call to
        // `memset_pattern16`.
        Self(f64x2::new([x, x]), f64x2::new([x, x]))
    }

    /// From each lane's value.
    #[inline(always)]
    pub(crate) const fn new(lanes: [f64; LANES]) -> Self {
        let [a, b, c, d] = lanes;
        Self(f64x2::new([a, b]), f64x2::new([c, d]))
    }

    /// Each lane's value.
    #[inline(always)]
    pub(crate) fn lanes(self) -> [f64; LANES] {
        let ([a, b], [c, d]) = (self.0.to_array(), self.1.to_array());
        [a, b, c, d]
    }

    /// Lane `i`'s value (0 past the last lane).
    #[inline(always)]
    pub(crate) fn lane(&self, i: usize) -> f64 {
        self.lanes().get(i).copied().unwrap_or(0.0)
    }

    /// Each lane's [`kn_math::det::max`]: NaN if either is, the greater, and `+0` over `−0`.
    #[inline(always)]
    pub(crate) fn max(self, o: Self) -> Self {
        Self(max2(self.0, o.0), max2(self.1, o.1))
    }

    /// Lanes greater than `o`'s.
    #[inline(always)]
    pub(crate) fn gt(self, o: Self) -> Mask {
        Mask(self.0.simd_gt(o.0), self.1.simd_gt(o.1))
    }

    /// Lanes not equal to `o`'s.
    #[inline(always)]
    pub(crate) fn ne(self, o: Self) -> Mask {
        Mask(self.0.simd_ne(o.0), self.1.simd_ne(o.1))
    }

    /// `a` where the mask is set, else `b`.
    #[inline(always)]
    pub(crate) fn select(m: Mask, a: Self, b: Self) -> Self {
        Self(m.0.bitselect(a.0, b.0), m.1.bitselect(a.1, b.1))
    }

    /// Each lane divided by `o`'s.
    #[inline(always)]
    pub(crate) fn over(self, o: Self) -> Self {
        Self(self.0 / o.0, self.1 / o.1)
    }

    /// Each lane divided by `h`.
    #[inline(always)]
    pub(crate) fn div(self, h: f64) -> Self {
        Self(self.0 / f64x2::new([h, h]), self.1 / f64x2::new([h, h]))
    }
}

#[inline(always)]
fn max2(a: f64x2, b: f64x2) -> f64x2 {
    let equal = a.simd_eq(b).bitselect(a & b, b);
    nan(a, b).bitselect(f64x2::new([f64::NAN, f64::NAN]), a.simd_gt(b).bitselect(a, equal))
}

/// Lanes where either is NaN.
#[inline(always)]
fn nan(a: f64x2, b: f64x2) -> f64x2 {
    a.simd_ne(a) | b.simd_ne(b)
}

impl Add for Wide {
    type Output = Self;
    #[inline(always)]
    fn add(self, o: Self) -> Self {
        Self(self.0 + o.0, self.1 + o.1)
    }
}

impl Sub for Wide {
    type Output = Self;
    #[inline(always)]
    fn sub(self, o: Self) -> Self {
        Self(self.0 - o.0, self.1 - o.1)
    }
}

impl Mul for Wide {
    type Output = Self;
    #[inline(always)]
    fn mul(self, o: Self) -> Self {
        Self(self.0 * o.0, self.1 * o.1)
    }
}

impl Neg for Wide {
    type Output = Self;
    #[inline(always)]
    fn neg(self) -> Self {
        Self(-self.0, -self.1)
    }
}

/// Two 3-vectors, one a lane, as three [`Wide`]s.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct WVec {
    pub(crate) x: Wide,
    pub(crate) y: Wide,
    pub(crate) z: Wide,
}

impl WVec {
    pub(crate) const ZERO: Self = Self { x: Wide::ZERO, y: Wide::ZERO, z: Wide::ZERO };

    /// From each lane's vector.
    #[inline(always)]
    pub(crate) fn new(lanes: [DVec3; LANES]) -> Self {
        Self { x: Wide::new(lanes.map(|v| v.x)), y: Wide::new(lanes.map(|v| v.y)), z: Wide::new(lanes.map(|v| v.z)) }
    }

    /// Each lane's vector.
    #[inline(always)]
    pub(crate) fn lanes(self) -> [DVec3; LANES] {
        let ([x0, x1, x2, x3], [y0, y1, y2, y3], [z0, z1, z2, z3]) = (self.x.lanes(), self.y.lanes(), self.z.lanes());
        [DVec3::new(x0, y0, z0), DVec3::new(x1, y1, z1), DVec3::new(x2, y2, z2), DVec3::new(x3, y3, z3)]
    }

    /// The dot product, in glam's order: `(x x' + y y') + z z'`.
    #[inline(always)]
    pub(crate) fn dot(self, o: Self) -> Wide {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Each lane scaled.
    #[inline(always)]
    pub(crate) fn scale(self, s: Wide) -> Self {
        Self { x: self.x * s, y: self.y * s, z: self.z * s }
    }
}

impl Add for WVec {
    type Output = Self;
    #[inline(always)]
    fn add(self, o: Self) -> Self {
        Self { x: self.x + o.x, y: self.y + o.y, z: self.z + o.z }
    }
}

impl Sub for WVec {
    type Output = Self;
    #[inline(always)]
    fn sub(self, o: Self) -> Self {
        Self { x: self.x - o.x, y: self.y - o.y, z: self.z - o.z }
    }
}

/// Two symmetric 3 × 3 matrices (an inverse inertia in world axes), one a lane: the diagonal and the three terms
/// above it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct WSym {
    pub(crate) xx: Wide,
    pub(crate) yy: Wide,
    pub(crate) zz: Wide,
    pub(crate) xy: Wide,
    pub(crate) xz: Wide,
    pub(crate) yz: Wide,
}

impl WSym {
    pub(crate) const ZERO: Self =
        Self { xx: Wide::ZERO, yy: Wide::ZERO, zz: Wide::ZERO, xy: Wide::ZERO, xz: Wide::ZERO, yz: Wide::ZERO };

    /// From each lane's matrix, read from its upper triangle.
    pub(crate) fn new(m: [kn_math::DMat3; LANES]) -> Self {
        Self {
            xx: Wide::new(m.map(|m| m.x_axis.x)),
            yy: Wide::new(m.map(|m| m.y_axis.y)),
            zz: Wide::new(m.map(|m| m.z_axis.z)),
            xy: Wide::new(m.map(|m| m.y_axis.x)),
            xz: Wide::new(m.map(|m| m.z_axis.x)),
            yz: Wide::new(m.map(|m| m.z_axis.y)),
        }
    }

    /// The matrix times a vector.
    /// Column `i` (the matrix is symmetric, so also row `i`).
    #[inline(always)]
    pub(crate) fn col(&self, i: usize) -> WVec {
        match i {
            0 => WVec { x: self.xx, y: self.xy, z: self.xz },
            1 => WVec { x: self.xy, y: self.yy, z: self.yz },
            _ => WVec { x: self.xz, y: self.yz, z: self.zz },
        }
    }

    /// The matrix in a frame's axes, `Fᵀ M F`: its entries are `f_i · M f_j`.
    pub(crate) fn in_frame(&self, f: &Frame) -> Self {
        let (u0, u1, u2) = (self.mul(f.n), self.mul(f.t1), self.mul(f.t2));
        Self { xx: f.n.dot(u0), yy: f.t1.dot(u1), zz: f.t2.dot(u2), xy: f.n.dot(u1), xz: f.n.dot(u2), yz: f.t1.dot(u2) }
    }

    #[inline(always)]
    pub(crate) fn mul(&self, v: WVec) -> WVec {
        WVec {
            x: self.xx * v.x + self.xy * v.y + self.xz * v.z,
            y: self.xy * v.x + self.yy * v.y + self.yz * v.z,
            z: self.xz * v.x + self.yz * v.y + self.zz * v.z,
        }
    }
}

/// An orthonormal frame in each lane, right-handed (`t2 = n × t1`): a contact's normal and friction directions.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Frame {
    pub(crate) n: WVec,
    pub(crate) t1: WVec,
    pub(crate) t2: WVec,
}

impl Frame {
    /// A world vector's parts along the frame's axes, `Fᵀ v`.
    #[inline(always)]
    pub(crate) fn to(&self, v: WVec) -> WVec {
        WVec { x: self.n.dot(v), y: self.t1.dot(v), z: self.t2.dot(v) }
    }

    /// The world vector with parts `v` along the frame's axes, `F v`.
    #[inline(always)]
    pub(crate) fn from(&self, v: WVec) -> WVec {
        self.n.scale(v.x) + self.t1.scale(v.y) + self.t2.scale(v.z)
    }
}

/// Part `i` of a vector (0, 1 or 2 for x, y and z).
#[inline(always)]
pub(crate) fn part(v: &WVec, i: usize) -> Wide {
    match i {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// Part `i` of a vector, to write.
#[inline(always)]
pub(crate) fn part_mut(v: &mut WVec, i: usize) -> &mut Wide {
    match i {
        0 => &mut v.x,
        1 => &mut v.y,
        _ => &mut v.z,
    }
}
