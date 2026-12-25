//! Eight single-precision numbers at once, vectors and symmetric tensors of them, and the turn between a body's
//! numbers side by side in memory and one number of eight bodies side by side in a register.

use kn_math::{DMat3, DVec3};
use wide::{f32x4, f32x8};

/// Constraints in a bundle.
pub(super) const LANES: usize = 8;

/// Eight numbers.
pub(super) type Eight = f32x8;

/// A number of the step's, rounded to single precision: what the sweeps read is relative to the bodies and to the
/// step's start, never a place in the world.
#[expect(clippy::as_conversions, clippy::cast_possible_truncation, reason = "the rounding is what is wanted")]
pub(super) fn near(x: f64) -> f32 {
    x as f32
}

/// `a` where `m` is set, else `b`.
#[inline(always)]
pub(super) fn select(m: Eight, a: Eight, b: Eight) -> Eight {
    m.bitselect(a, b)
}

/// Where `a > b`.
#[inline(always)]
pub(super) fn above(a: Eight, b: Eight) -> Eight {
    a.simd_gt(b)
}

/// Where `a ≥ b`.
#[inline(always)]
pub(super) fn at_least(a: Eight, b: Eight) -> Eight {
    a.simd_ge(b)
}

/// One over `x` where it is more than nothing, else none.
#[inline(always)]
pub(super) fn inverse(x: Eight) -> Eight {
    let (one, zero) = (Eight::splat(1.0), Eight::ZERO);
    let live = above(x, Eight::splat(f32::MIN_POSITIVE));
    select(live, one / select(live, x, one), zero)
}

/// Eight vectors.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Vec8 {
    pub(super) x: Eight,
    pub(super) y: Eight,
    pub(super) z: Eight,
}

impl Vec8 {
    pub(super) const ZERO: Self = Self { x: Eight::ZERO, y: Eight::ZERO, z: Eight::ZERO };

    pub(super) fn new(v: [DVec3; LANES]) -> Self {
        Self {
            x: Eight::new(v.map(|v| near(v.x))),
            y: Eight::new(v.map(|v| near(v.y))),
            z: Eight::new(v.map(|v| near(v.z))),
        }
    }

    #[inline(always)]
    pub(super) fn dot(self, o: Self) -> Eight {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    #[inline(always)]
    pub(super) fn cross(self, o: Self) -> Self {
        Self { x: self.y * o.z - self.z * o.y, y: self.z * o.x - self.x * o.z, z: self.x * o.y - self.y * o.x }
    }

    /// Where the unit quaternions of vector part `self` and scalar part `s` take the points `r`, less `r`: exact, not
    /// the turn's first order, `2 q × (q × r + s r)`.
    #[inline(always)]
    pub(super) fn moves(self, s: Eight, r: Self) -> Self {
        let c = self.cross(r);
        (self.cross(c) + c * s) * Eight::splat(2.0)
    }
}

impl core::ops::Add for Vec8 {
    type Output = Self;
    #[inline(always)]
    fn add(self, o: Self) -> Self {
        Self { x: self.x + o.x, y: self.y + o.y, z: self.z + o.z }
    }
}

impl core::ops::Sub for Vec8 {
    type Output = Self;
    #[inline(always)]
    fn sub(self, o: Self) -> Self {
        Self { x: self.x - o.x, y: self.y - o.y, z: self.z - o.z }
    }
}

impl core::ops::Mul<Eight> for Vec8 {
    type Output = Self;
    #[inline(always)]
    fn mul(self, s: Eight) -> Self {
        Self { x: self.x * s, y: self.y * s, z: self.z * s }
    }
}

/// Eight symmetric tensors.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Sym8 {
    pub(super) xx: Eight,
    pub(super) yy: Eight,
    pub(super) zz: Eight,
    pub(super) xy: Eight,
    pub(super) xz: Eight,
    pub(super) yz: Eight,
}

impl Sym8 {
    pub(super) const ZERO: Self =
        Self { xx: Eight::ZERO, yy: Eight::ZERO, zz: Eight::ZERO, xy: Eight::ZERO, xz: Eight::ZERO, yz: Eight::ZERO };

    pub(super) fn new(m: [DMat3; LANES]) -> Self {
        let pick = |f: fn(&DMat3) -> f64| Eight::new(m.map(|m| near(f(&m))));
        Self {
            xx: pick(|m| m.x_axis.x),
            yy: pick(|m| m.y_axis.y),
            zz: pick(|m| m.z_axis.z),
            xy: pick(|m| m.y_axis.x),
            xz: pick(|m| m.z_axis.x),
            yz: pick(|m| m.z_axis.y),
        }
    }

    #[inline(always)]
    pub(super) fn times(&self, v: Vec8) -> Vec8 {
        Vec8 {
            x: self.xx * v.x + self.xy * v.y + self.xz * v.z,
            y: self.xy * v.x + self.yy * v.y + self.yz * v.z,
            z: self.xz * v.x + self.yz * v.y + self.zz * v.z,
        }
    }
}

/// Eight bodies' eight numbers, turned: row `i` of column `j` for row `j` of column `i`. Its own inverse.
#[inline(always)]
pub(super) fn turned(rows: [Eight; LANES]) -> [Eight; LANES] {
    if cfg!(target_feature = "avx") {
        return Eight::transpose(rows);
    }
    // `wide` turns eight by eight one number at a time where a register holds four: four by four, it has the means.
    let [a, b, c, d, e, f, g, h]: [[f32x4; 2]; LANES] = wide::bytemuck::cast(rows);
    let [top, low] = [[a, b, c, d], [e, f, g, h]];
    let quarter = |four: [[f32x4; 2]; 4], half: fn([f32x4; 2]) -> f32x4| f32x4::transpose(four.map(half));
    let (first, second) = (|[x, _]: [f32x4; 2]| x, |[_, y]: [f32x4; 2]| y);
    let [p0, p1, p2, p3] = quarter(top, first);
    let [q0, q1, q2, q3] = quarter(low, first);
    let [r0, r1, r2, r3] = quarter(top, second);
    let [s0, s1, s2, s3] = quarter(low, second);
    wide::bytemuck::cast([[p0, q0], [p1, q1], [p2, q2], [p3, q3], [r0, s0], [r1, s1], [r2, s2], [r3, s3]])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eight_by_eight_turned_twice_is_itself_and_once_has_rows_for_columns() {
        let rows: [Eight; LANES] = core::array::from_fn(|i| {
            Eight::new(core::array::from_fn(|j| near(f64::from(u32::try_from(8 * i + j).unwrap_or(0)))))
        });
        let once = turned(rows);
        for (i, r) in once.iter().enumerate() {
            let want: [f32; LANES] = core::array::from_fn(|j| near(f64::from(u32::try_from(8 * j + i).unwrap_or(0))));
            assert_eq!(r.to_array(), want);
        }
        assert_eq!(turned(once).map(|r| r.to_array()), rows.map(|r| r.to_array()));
    }

    #[test]
    fn a_turn_by_a_quaternion_moves_points_as_the_rotation_does() {
        let q = kn_math::DQuat::from_scaled_axis(DVec3::new(0.3, -0.7, 0.2));
        let r = DVec3::new(1.0, 2.0, -0.5);
        let vec = Vec8::new([DVec3::new(q.x, q.y, q.z); LANES]);
        let got = vec.moves(Eight::splat(near(q.w)), Vec8::new([r; LANES]));
        let want = q * r - r;
        for (g, w) in [(got.x, want.x), (got.y, want.y), (got.z, want.z)] {
            assert!(g.to_array().iter().all(|&g| (f64::from(g) - w).abs() < 1e-6));
        }
    }
}
