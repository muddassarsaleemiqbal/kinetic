//! A lip's geometry against the ground: which way it advances, whether it is in the bank, and the ground's whole
//! 40 µm units.

use kn_math::DVec3;
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::Meters;

/// A lip's forward direction from its ends: `+y × (ends[1] − ends[0])`, level, a unit vector (zero for a lip
/// standing upright).
pub(crate) fn forward(ends: [DVec3; 2]) -> DVec3 {
    let f = DVec3::Y.cross(ends[1] - ends[0]);
    DVec3::new(f.x, 0.0, f.z).normalize_or_zero()
}

/// Whether either end of a lip at `ends` is under the bank's surface.
pub(crate) fn under_bank(ground: &kn_terrain_world::World, ends: &[DVec3; 2]) -> bool {
    ends.iter().any(|p| {
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        f64_of(ground.solid_units(cell)) * UNIT.value() > p.y
    })
}

/// The centre of `cell`, at height zero.
pub(crate) fn centre(cell: CellPos) -> DVec3 {
    let c = CELL.value();
    DVec3::new((f64_of(cell.x) + 0.5) * c, 0.0, (f64_of(cell.z) + 0.5) * c)
}

/// `n` as an `f64` (exact below 2⁵³; the ground's heights are far inside it).
pub(crate) fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or_else(|_| if n < 0 { f64::from(i32::MIN) } else { f64::from(i32::MAX) }, f64::from)
}

/// The floor of `v` as a whole number, saturating near ±2³¹ units (±86 km, past any ground).
pub(crate) fn whole(v: f64) -> i64 {
    i64::from(to_i32(libm::floor(v.clamp(-2_147_483_647.0, 2_147_483_647.0))))
}

/// `part` of `total` ticks, to a millionth: finer than any edge in the ground is known.
pub(crate) fn share(total: u64, part: f64) -> u64 {
    let millionths = u128::try_from(whole(part.clamp(0.0, 1.0) * 1e6)).unwrap_or(0);
    u64::try_from(u128::from(total) * millionths / 1_000_000).unwrap_or(total)
}

/// A whole `f` in `i32`'s range as an `i32`, by halving.
fn to_i32(f: f64) -> i32 {
    let neg = f < 0.0;
    let mut left = libm::fabs(f);
    let mut out: i32 = 0;
    for bit in (0..31).rev() {
        let w = libm::ldexp(1.0, bit);
        if left >= w {
            left -= w;
            out |= 1 << bit;
        }
    }
    if neg { -out } else { out }
}
