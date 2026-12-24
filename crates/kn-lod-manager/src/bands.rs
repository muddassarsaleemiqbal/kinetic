//! The tier bands with their spatial and temporal hysteresis (`lod.md` §3.3, §3.4): each boundary promotes at its
//! edge and demotes only a quarter further out and after a dwell, so an entity hovering at an edge never thrashes.

use kn_lod_core::SimLod;

/// Each boundary's promote edge on the priority, mm: LOD0/1 at 30 m (the pixel-error band), LOD1/2 at 70 m, LOD2/3 at
/// 320 m (the far pre-fetch ring's inner edge).
pub const EDGES: [u32; 3] = [30_000, 70_000, 320_000];
/// The dwell before a demotion across each boundary, 240 Hz ticks: 2, 3 and 5 s.
pub const DWELL: [u64; 3] = [480, 720, 1200];

/// A boundary's demote edge: a quarter past its promote edge.
#[must_use]
pub const fn demote_edge(edge: u32) -> u32 {
    edge.saturating_add(edge / 4)
}

/// A boundary's pre-fetch edge, where the off-thread build for the finer tier starts: five eighths past its promote
/// edge (520 m for the 320 m ring).
#[must_use]
pub const fn prefetch_edge(edge: u32) -> u32 {
    edge.saturating_add(edge / 8 * 5)
}

/// The edge past which a build that was started for the finer tier and never used is let go: a quarter past where it was
/// started, as a tier's own demote edge is past its promote edge.
#[must_use]
pub const fn evict_edge(edge: u32) -> u32 {
    demote_edge(prefetch_edge(edge))
}

/// The tier a priority sits in with no history: past how many promote edges it lies, LOD3 only on a route.
#[must_use]
pub fn natural(priority: u32, route: bool) -> SimLod {
    let past = EDGES.iter().filter(|&&e| priority > e).count();
    let tier = SimLod::ALL.get(past).copied().unwrap_or(SimLod::Statistical);
    cap(tier, route)
}

/// LOD3 is only for an entity with a driver on its route; without one it stays at LOD2.
#[must_use]
pub fn cap(tier: SimLod, route: bool) -> SimLod {
    if tier == SimLod::Statistical && !route { SimLod::Lumped } else { tier }
}

/// Where an entity at `current` (a stepped tier) wants to go: as fine as its promote edges allow, at once; or one tier
/// coarser once it is past that boundary's demote edge and has dwelt `since` ticks; or where it is.
#[must_use]
pub fn ideal(current: SimLod, priority: u32, route: bool, since: u64) -> SimLod {
    let finer = natural(priority, route);
    if finer < current {
        return finer;
    }
    let boundary = current.index();
    let (Some(&edge), Some(&dwell)) = (EDGES.get(boundary), DWELL.get(boundary)) else { return current };
    match current.coarser() {
        Some(next) if priority >= demote_edge(edge) && since >= dwell => cap(next, route),
        _ => current,
    }
}
