//! A block's plan: how many ticks of which kinds leave each cell, and to which neighbour. Read only.

use std::sync::LazyLock;

use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::Meters;

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, DIRS, UNIT, UNITS_PER_CELL};
use crate::loose::BLOCK_AREA;
use crate::relax::floor_u64;
use crate::relax::gather::{LANDS, part};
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
    /// The parts of the nine blocks round it that its flows land in ([`part`]), a bit each.
    pub(crate) lands: u128,
}

/// Plans block `key` from the world as it stands.
pub(crate) fn plan_block(world: &World, key: BlockKey) -> Plan {
    let mut plan = Plan { key, flows: Vec::new(), moving: [0; 4], lands: 0 };
    let Some(block) = world.loose.get(key) else {
        return plan;
    };
    let window = Window::around(world, key);
    let corner = key.origin();
    let diagonal = real(u64::try_from(UNITS_PER_CELL).unwrap_or(0)) * libm::sqrt(2.0);
    let axial = real(u64::try_from(UNITS_PER_CELL).unwrap_or(0));
    let gentlest = *GENTLEST;
    let runs = DIRS.map(|d| if d.diagonal { diagonal } else { axial });
    let least = runs.map(|run| gentlest * run + SETTLE);
    let wetness = world.wetness(corner);
    // The last cell's slope, and how far over a cell each way it lets one stand and starts it sliding.
    let mut last: Option<(Slope, [[f64; 8]; 2])> = None;
    // Where no link is steeper than the flattest any soil lies at by more than it settles to, none is than its own: most of a heap at rest is not worth the look at its soil.
    let steep = window.steep(&least);
    let cells = (0..)
        .step_by(16)
        .zip(steep)
        .flat_map(|(row, bits)| (0..16).filter(move |x| bits >> x & 1 == 1).map(move |x| row + x));
    for i in cells {
        let Some((h, round)) = window.round(i % 16, i / 16) else { continue };
        let ticks = block.cell(i);
        let Some(kind) = dominant(ticks) else {
            continue;
        };
        let loose = loose_units(ticks);
        let cell = CellPos::new(corner.x + local(i % 16), corner.z + local(i / 16));
        let slope = wetness.slope(cell, kind, Meters::new(loose * UNIT.value()));
        let [stops, starts] = match last {
            Some((was, both)) if was == slope => both,
            _ => {
                let repose = slope.angle().value();
                [repose, repose + START_MARGIN].map(|angle| {
                    let tan = libm::tan(angle);
                    runs.map(|run| tan * run)
                })
            }
        };
        last = Some((slope, [stops, starts]));
        let mut excess = [0.0f64; 8];
        let mut slides = false;
        for ((e, toe), (stop, start)) in excess.iter_mut().zip(round).zip(stops.into_iter().zip(starts)) {
            let drop = h - toe;
            slides |= drop > start;
            *e = (drop - stop).max(0.0);
        }
        let most = excess.iter().copied().fold(0.0, f64::max);
        if !(slides || block.moving(i)) || most <= SETTLE {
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
        if plan.flows.is_empty() {
            plan.flows.reserve(BLOCK_AREA / 4);
        }
        // Soil of one kind, as most is, has nothing to share out among its kinds.
        let pure = ticks.iter().filter(|&&n| n > 0).count() == 1;
        let mut ledger = Ledger::new();
        if !pure {
            for (k, n) in SoilKind::ALL.iter().zip(ticks) {
                let _ = ledger.add(*k, u64::from(n));
            }
        }
        for (dir, share) in apportion(leave, weights).into_iter().enumerate() {
            if share > 0 {
                let taken = if pure {
                    let share = u32::try_from(share).unwrap_or(0);
                    ticks.map(|n| if n > 0 { share } else { 0 })
                } else {
                    ledger.take(share).all().map(|n| u32::try_from(n).unwrap_or(0))
                };
                plan.flows.push(Flow { from: i, dir, ticks: taken });
                plan.lands |=
                    LANDS.get(i).and_then(|from| from.get(dir)).map_or(0, |&(place, cell)| 1 << part(place, cell));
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
    let most = ticks.into_iter().fold(0, u32::max);
    ticks.iter().position(|&n| n == most && n > 0).and_then(|i| SoilKind::ALL.get(i)).copied()
}

/// A cell's column or row in its block, `0..16`.
fn local(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(0).rem_euclid(BLOCK_CELLS)
}
