//! A block's plan: how many ticks of which kinds leave each cell, and to which neighbour. Read only.

use std::sync::LazyLock;

use kn_terrain_soil::SoilKind;
use kn_units::{Meters, floor};

use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, DIRS, UNIT, UNITS_PER_CELL};
use crate::loose::{BLOCK_AREA, LooseBlock};
use crate::relax::floor_u64;
use crate::relax::gather::{LANDS, part};
use crate::relax::share::{apportion, floored, real, split, splits, whole};
use crate::relax::window::{LOOSE, Window};
use crate::world::{Slope, World, lies_table};

/// A cell is settled when no link is more than 1 mm (25 units) above its stopping slope (`terrain.md` §4.3,
/// `SETTLE_TOLERANCE`).
pub const SETTLE: f64 = 25.0;

/// How much steeper than its angle of repose a resting heap stands before it starts to slide: 2°. Jaeger, Liu and
/// Nagel, "Relaxation at the angle of repose", *Physical Review Letters* 62(1):40–43, 1989, measured the maximum angle
/// of stability about 2° above the angle of repose for dry granular material; the design's range is 2–5°.
pub const START_MARGIN: f64 = 2.0 * core::f64::consts::PI / 180.0;

/// The flattest slope each kind lies at, wet, dry or frozen, and the flattest it starts to slide at: a thousandth under them, for the roundings.
pub(super) static GENTLEST: LazyLock<[[f64; 2]; 8]> = LazyLock::new(|| {
    lies_table().map(|row| {
        let least = row.into_iter().fold(1.0, f64::min);
        [least, libm::tan(libm::atan(least) + START_MARGIN)].map(|slope| 0.999 * slope)
    })
});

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

impl Plan {
    /// Shares `leave` of the `total` ticks that cell `from` holds of its `kinds` among the eight ways by their `weights`, each way's by the kinds in
    /// proportion to what is left of each.
    fn share<const N: usize>(
        &mut self,
        (from, leave): (usize, f64),
        weights: &[f64; 8],
        kinds: &[usize; N],
        (mut held, mut total): ([f64; N], f64),
    ) {
        let sum: f64 = weights.iter().sum();
        let exact = splits(leave, sum) && splits(leave, total);
        let shares = if exact { split(leave, weights, sum) } else { split_wide(leave, weights) };
        // Soil of one kind, as most is, has nothing to share out among its kinds.
        let pure = held.iter().map(|&n| u32::from(n > 0.0)).sum::<u32>() == 1;
        for (dir, share) in shares.into_iter().enumerate().filter(|&(_, share)| share > 0.0) {
            let taken = if pure {
                held.map(|n| if n > 0.0 { share } else { 0.0 })
            } else if exact {
                split(share, &held, total)
            } else {
                split_wide(share, &held)
            };
            held.iter_mut().zip(&taken).for_each(|(n, t)| *n -= t);
            total -= share;
            let mut ticks = [0; 8];
            for (&kind, taken) in kinds.iter().zip(taken) {
                if let Some(n) = ticks.get_mut(kind) {
                    *n = whole(taken);
                }
            }
            self.flows.push(Flow { from, dir, ticks });
            self.lands |=
                LANDS.get(from).and_then(|from| from.get(dir)).map_or(0, |&(place, cell)| 1 << part(place, cell));
        }
    }
}

/// [`split`] where its products may not be exact: in integers.
fn split_wide<const N: usize>(total: f64, parts: &[f64; N]) -> [f64; N] {
    let count = |x: f64| floor_u64(x).unwrap_or(0);
    apportion(count(total), parts.map(count)).map(real)
}

/// Plans block `key` from the world as it stands.
pub(crate) fn plan_block(world: &World, key: BlockKey) -> Plan {
    let mut plan = Plan { key, flows: Vec::new(), moving: [0; 4], lands: 0 };
    let Some(block) = world.loose.get(key) else {
        return plan;
    };
    // By the kinds it holds, which most blocks have two or three of.
    if let Some(few) = block.few() {
        plan.cells(world, block, (few.kinds(), few.densities()), |i| few.cell(i));
    } else {
        plan.cells(world, block, (SoilKind::ALL.map(SoilKind::index), *LOOSE), |i| block.cell(i));
    }
    // What is too thin to move a tick lies still.
    if plan.flows.is_empty() {
        plan.moving = [0; 4];
    }
    plan
}

impl Plan {
    /// Plans the cells of its `block`, which hold `ticks` of each of `kinds`, by index, of these loose densities.
    fn cells<const N: usize>(
        &mut self,
        world: &World,
        block: &LooseBlock,
        (kinds, densities): ([usize; N], [f64; N]),
        ticks: impl Fn(usize) -> [u32; N],
    ) {
        let window = Window::around(world, self.key);
        let corner = self.key.origin();
        let axial = real(u64::try_from(UNITS_PER_CELL).unwrap_or(0));
        let across = [axial, axial * libm::sqrt(2.0)];
        let runs = DIRS.map(|d| if d.diagonal { across[1] } else { across[0] });
        let gentlest = kinds
            .iter()
            .filter_map(|&k| GENTLEST.get(k))
            .fold([f64::INFINITY; 2], |[a, b], of| [a.min(of[0]), b.min(of[1])]);
        let least = across.map(|run| gentlest[0] * run + SETTLE);
        let starts = across.map(|run| gentlest[1] * run);
        let wetness = world.wetness(corner);
        // The slope that each kind's last cell lay at, and how far over a cell each way it lets one stand and starts it sliding.
        let mut last: [Option<(Slope, [[f64; 8]; 2])>; 8] = [None; 8];
        // Where no link is steeper than the flattest that any of its soils lies at, none is than its own: most of a heap at rest is not worth the look at
        // its soil.
        let steep = window.steep(block.flowing(), [least, starts]);
        let rows = (0..).step_by(16).zip(steep);
        let cells = rows.flat_map(|(row, bits)| (0..16).filter(move |x| bits >> x & 1 == 1).map(move |x| row + x));
        for i in cells {
            let Some((h, round)) = window.round(i % 16, i / 16) else { continue };
            let held = ticks(i).map(f64::from);
            // The kind with the most ticks, the lower kind on a tie.
            let (_, most) =
                held.iter().zip(&kinds).fold((0.0, 8), |most, (&n, &kind)| if n > most.0 { (n, kind) } else { most });
            let (Some(kind), Some(last)) = (SoilKind::ALL.get(most).copied(), last.get_mut(most)) else { continue };
            let mut units = held;
            units.iter_mut().zip(&densities).for_each(|(n, density)| *n /= density);
            let loose = units.into_iter().fold(0.0, |sum, n| sum + n);
            let cell = CellPos::new(corner.x + local(i % 16), corner.z + local(i / 16));
            let slope = wetness.slope(cell, kind, Meters::new(loose * UNIT.value()));
            let [stops, starts] = match last {
                Some((was, both)) if *was == slope => *both,
                _ => last.insert((slope, stands(slope, &runs))).1,
            };
            let drops = round.map(|toe| h - toe);
            let mut excess = [0.0f64; 8];
            for ((e, drop), stop) in excess.iter_mut().zip(&drops).zip(&stops) {
                let over = drop - stop;
                *e = if over > 0.0 { over } else { 0.0 };
            }
            let slides = drops.iter().zip(&starts).fold(false, |any, (drop, start)| any | (drop > start));
            let most = excess.iter().fold(0.0, |most, &e| if e > most { e } else { most });
            if !(slides || block.moving(i)) || most <= SETTLE {
                continue;
            }
            let total: f64 = held.iter().sum();
            // Half the largest excess leaves, split among the downhill links by their excess (`terrain.md` §4.3).
            let out = (most / 2.0).min(loose);
            let leave = if out >= loose { total } else { floor(total * out / loose).min(total) };
            if leave <= 0.0 {
                continue;
            }
            if self.flows.is_empty() {
                self.flows.reserve(BLOCK_AREA / 4);
            }
            self.share((i, leave), &excess.map(|e| floored(e * 1024.0)), &kinds, (held, total));
            if let Some(word) = self.moving.get_mut(i / 64) {
                *word |= 1 << (i % 64);
            }
        }
    }
}

/// How far over a cell the soil that lies at `slope` lets one `runs` away stand, and how far over it starts to slide.
fn stands(slope: Slope, runs: &[f64; 8]) -> [[f64; 8]; 2] {
    let repose = slope.angle().value();
    [repose, repose + START_MARGIN].map(|angle| {
        let tan = libm::tan(angle);
        runs.map(|run| tan * run)
    })
}

/// A cell's column or row in its block, `0..16`.
fn local(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(0).rem_euclid(BLOCK_CELLS)
}
