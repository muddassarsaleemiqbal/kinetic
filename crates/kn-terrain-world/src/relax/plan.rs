//! A block's plan: how many ticks of which kinds leave each cell, and to which neighbour. Read only.

use std::sync::LazyLock;

use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::Meters;

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, DIRS, Dir, UNIT, UNITS_PER_CELL};
use crate::loose::BLOCK_AREA;
use crate::relax::floor_u64;
use crate::relax::share::{apportion, real};
use crate::relax::window::{Window, loose_units};
use crate::world::{Slope, World, lies_table};

/// A cell is settled when no link is more than 1 mm (25 units) above its stopping slope (`terrain.md` §4.3,
/// `SETTLE_TOLERANCE`).
pub const SETTLE: f64 = 25.0;

/// How much steeper than its angle of repose a resting heap stands before it starts to slide: 2°. Jaeger, Liu and
/// Nagel, "Relaxation at the angle of repose", *Physical Review Letters* 62(1):40–43, 1989, measured the maximum angle
/// of stability about 2° above the angle of repose for dry granular material; the design's range is 2–5°.
pub const START_MARGIN: f64 = 2.0 * core::f64::consts::PI / 180.0;

/// The flattest slope any soil lies at, wet or dry: a thousandth under it, for the roundings.
static GENTLEST: LazyLock<f64> =
    LazyLock::new(|| 0.999 * lies_table().as_flattened().iter().copied().fold(f64::INFINITY, f64::min));

/// Ticks leaving one cell for one neighbour.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Flow {
    /// The cell it leaves, `0..256` in its block.
    pub(crate) from: usize,
    /// Which of [`DIRS`] it goes to.
    pub(crate) dir: usize,
    /// Ticks by kind.
    pub(crate) ticks: [u32; 8],
}

/// One block's plan.
pub(crate) struct Plan {
    /// The block.
    pub(crate) key: BlockKey,
    /// Every flow, by cell and then direction.
    pub(crate) flows: Vec<Flow>,
    /// The cells that flow this pass, a bit each ([`crate::loose::LooseBlock::flowing`]).
    pub(crate) moving: [u64; 4],
}

/// Plans block `key` from the world as it stands.
pub(crate) fn plan_block(world: &World, key: BlockKey) -> Plan {
    let mut plan = Plan { key, flows: Vec::new(), moving: [0; 4] };
    let Some(block) = world.loose.get(key) else {
        return plan;
    };
    let window = Window::around(world, key);
    let corner = key.origin();
    let diagonal = real(u64::try_from(UNITS_PER_CELL).unwrap_or(0)) * libm::sqrt(2.0);
    let axial = real(u64::try_from(UNITS_PER_CELL).unwrap_or(0));
    let gentlest = *GENTLEST;
    let mut last: Option<(Slope, f64, f64)> = None;
    for i in 0..BLOCK_AREA {
        let ticks = block.cell(i);
        let Some(kind) = dominant(ticks) else {
            continue;
        };
        let (lx, lz) = (local(i % 16), local(i / 16));
        let loose = loose_units(ticks);
        let cell = CellPos::new(corner.x + lx, corner.z + lz);
        let h = window.height(lx, lz);
        // Where no link is steeper than the flattest any soil lies at by more than it settles to, none is than its own: most of a heap at rest is not worth the look at its soil.
        let flat = |d: &Dir| {
            let run = if d.diagonal { diagonal } else { axial };
            h - window.height(lx + d.dx, lz + d.dz) <= gentlest * run + SETTLE
        };
        if DIRS.iter().all(flat) {
            continue;
        }
        let slope = world.slope(cell, kind, Meters::new(loose * UNIT.value()));
        let (stop, start) = match last {
            Some((was, stop, start)) if was == slope => (stop, start),
            _ => {
                let repose = slope.angle().value();
                (libm::tan(repose), libm::tan(repose + START_MARGIN))
            }
        };
        last = Some((slope, stop, start));
        let mut excess = [0.0f64; 8];
        let mut starts = false;
        for (e, d) in excess.iter_mut().zip(&DIRS) {
            let run = if d.diagonal { diagonal } else { axial };
            let drop = h - window.height(lx + d.dx, lz + d.dz);
            starts |= drop > start * run;
            *e = (drop - stop * run).max(0.0);
        }
        let most = excess.iter().copied().fold(0.0, f64::max);
        if !(starts || block.moving(i)) || most <= SETTLE {
            continue;
        }
        let total: u64 = ticks.iter().map(|&n| u64::from(n)).sum();
        // Half the largest excess leaves, split among the downhill links by their excess (`terrain.md` §4.3).
        let out = (most / 2.0).min(loose);
        let leave = if out >= loose { total } else { floor_u64(real(total) * out / loose).unwrap_or(0).min(total) };
        if leave == 0 {
            continue;
        }
        let weights = excess.map(|e| floor_u64(e * 1024.0).unwrap_or(0));
        let mut ledger = Ledger::new();
        for (k, n) in SoilKind::ALL.iter().zip(ticks) {
            let _ = ledger.add(*k, u64::from(n));
        }
        for (dir, share) in apportion(leave, weights).into_iter().enumerate() {
            if share > 0 {
                let part = ledger.take(share).all().map(|n| u32::try_from(n).unwrap_or(0));
                plan.flows.push(Flow { from: i, dir, ticks: part });
            }
        }
        if let Some(word) = plan.moving.get_mut(i / 64) {
            *word |= 1 << (i % 64);
        }
    }
    // What is too thin to move a tick lies still.
    if plan.flows.is_empty() {
        plan.moving = [0; 4];
    }
    plan
}

/// The kind with the most ticks, the lower kind on a tie; `None` for an empty cell.
fn dominant(ticks: [u32; 8]) -> Option<SoilKind> {
    let mut best: Option<(u32, SoilKind)> = None;
    for (k, n) in SoilKind::ALL.iter().zip(ticks) {
        if n > 0 && best.is_none_or(|(b, _)| n > b) {
            best = Some((n, *k));
        }
    }
    best.map(|(_, k)| k)
}

/// A cell's column or row in its block, `0..16`.
fn local(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(0).rem_euclid(BLOCK_CELLS)
}
