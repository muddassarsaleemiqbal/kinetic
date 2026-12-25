//! A lip's geometry against the ground: which way it advances, whether it is in the bank, and the ground's whole
//! 40 µm units.

use kn_math::DVec3;
use kn_terrain_world::{CELL, CellPos, UNIT};
use kn_units::{Meters, floor_u64};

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

/// How high a lip at `[a, b]` is over `cell`'s middle, m: where along it that lies, or at its nearer end.
pub(crate) fn high([a, b]: [DVec3; 2], cell: CellPos) -> f64 {
    let along = (b - a).with_y(0.0);
    let t = ((centre(cell) - a).with_y(0.0).dot(along) / along.length_squared().max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
    a.y + t * (b.y - a.y)
}

/// The most strips a lip is cut up in, and their places on one `long` metres, 0 to 1: a cell to a strip.
const STRIPS: usize = 24;
pub(crate) fn strips(long: f64) -> impl Iterator<Item = f64> {
    let count = usize::try_from(whole((long / CELL.value()).ceil())).unwrap_or(1).clamp(1, STRIPS);
    let n = f64::from(u32::try_from(count).unwrap_or(1));
    (0..count).map(move |i| (f64::from(u32::try_from(i).unwrap_or(0)) + 0.5) / n)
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

/// A whole `f` in `i32`'s range as an `i32`.
fn to_i32(f: f64) -> i32 {
    let n = floor_u64(libm::fabs(f).clamp(0.0, 2_147_483_647.0)).and_then(|n| i32::try_from(n).ok()).unwrap_or(0);
    if f < 0.0 { -n } else { n }
}
