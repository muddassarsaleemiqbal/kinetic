//! The deterministic integer priority (`lod.md` §3.2): `S = d / (w_vis w_size w_work w_approaching)`, the distance
//! in millimetres from the player's body or vehicle, each weight in Q10 (1024 for 1.0), integer arithmetic only, so
//! no order of summation can change it. Lower is nearer, and comes first.

/// What the manager knows of an entity's place each 60 Hz evaluation, from the bit-identical simulation state.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Seen {
    /// Its position, mm.
    pub position: [i64; 3],
    /// The radius of the sphere that bounds it, mm.
    pub radius: u64,
    /// How fast it closes on the player, mm/s; negative when moving away.
    pub closing: i64,
    /// Whether it is inside the recorded camera frustum.
    pub in_frustum: bool,
    /// Whether it is a player-owned working machine (a running genset, an operating crane or pump).
    pub working: bool,
}

/// 1.0 in Q10.
const ONE: u128 = 1024;

/// The integer square root, the largest `r` with `r² ≤ n`.
#[must_use]
pub fn isqrt(n: u128) -> u128 {
    // Two things in one world are near enough for half the bits, which divide many times faster.
    u64::try_from(n).map_or_else(|_| n.isqrt(), |n| n.isqrt().into())
}

/// The distance between two points, mm, exact to the millimetre below.
#[must_use]
pub fn distance(a: [i64; 3], b: [i64; 3]) -> u128 {
    let square = |i: usize| {
        let d = u128::from(a.get(i).copied().unwrap_or(0).abs_diff(b.get(i).copied().unwrap_or(0)));
        d * d
    };
    isqrt(square(0) + square(1) + square(2))
}

/// The weights in Q10: frustum 1.0 inside, 0.55 behind; size `clamp(R / 3 m, 0.5, 4)`; work 1.4 for a working
/// machine; approaching `1 + 0.5 clamp(closing / 30 m/s, 0, 1)`.
#[must_use]
pub fn weights(seen: &Seen) -> [u128; 4] {
    let vis = if seen.in_frustum { ONE } else { 563 };
    let size = (u128::from(seen.radius) * ONE / 3000).clamp(ONE / 2, 4 * ONE);
    let work = if seen.working { 1434 } else { ONE };
    let closing = u128::from(seen.closing.max(0).unsigned_abs());
    let approaching = ONE + (closing * (ONE / 2) / 30_000).min(ONE / 2);
    [vis, size, work, approaching]
}

/// The priority of an entity seen from `anchor`, the player's body or vehicle, mm; saturates at `u32::MAX`.
#[must_use]
pub fn priority(anchor: [i64; 3], seen: &Seen) -> u32 {
    let d = distance(anchor, seen.position);
    let [vis, size, work, approaching] = weights(seen);
    let product = (vis * size * work * approaching).max(1);
    let over = d.saturating_mul(ONE * ONE * ONE * ONE);
    let score = match (u64::try_from(over), u64::try_from(product)) {
        (Ok(over), Ok(product)) => (over / product).into(),
        _ => over / product,
    };
    u32::try_from(score).unwrap_or(u32::MAX)
}
