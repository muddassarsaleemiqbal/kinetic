//! What runs onto the site from the land above it (`air-water-hydro.md` §2.4, item 6).
//!
//! - **Which land** is found on the ground as it was before anyone dug: water leaves a node for the steepest way down to one of its eight
//!   neighbours (O'Callaghan & Mark, *Computer Vision, Graphics, and Image Processing* 28, 1984), and each piece of the site's edge has
//!   all the nodes within [`REACH`] whose water comes to it. A hollow outside keeps what runs into it.
//! - **A river or a ditch** whose bed crosses the site's edge brings its whole flow in at one patch, as long as it is said to run ([`Above::stream`]).
//! - **How much** of the rain on it runs off is what its soil, wetted as the site's own is, does not take in at the time.
//! - **How soon** it comes is one store's delay (Nash's cascade of one; Chow, Maidment & Mays, *Applied Hydrology*, 1988, §8.5), six tenths of the time
//!   water takes from the farthest of it (Kirpich's `0.0195 L^0.77 S^−0.385` minutes, *ibid.* table 5.7.1).

use crate::landslide::ticks;
use kn_math::det;
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilWater;
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, UNIT};

/// How far out of the site the land counts, patches: 256 m. A node of it stands in each patch's middle.
const REACH: i64 = 64;
/// The least land whose water is brought, m²: less is what the site's own edge would have wetted.
const LEAST: f64 = 100.0;
/// The least it falls on its way, for the time it takes.
const FLATTEST: f64 = 1e-3;

/// One piece of land that drains onto the site at one patch of its edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Slope {
    /// The patch's low corner.
    at: CellPos,
    /// Its area, m², and how long its water takes, s.
    area: f64,
    slow: f64,
    /// How wet its soil is, 0 to 1.
    wet: f64,
    /// The water on its way over it, m deep, and what of a nanometre is still owed the site, nm on one cell.
    holds: f64,
    owed: f64,
}

/// The land above a site.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Above {
    slopes: Vec<Slope>,
    /// The streams: the low corner of the patch each comes in at, its flow, m³/s, and what it still owes, nm on one cell.
    streams: Vec<(CellPos, f64, f64)>,
}

/// A node of the land: where, how high, m, and how it drains.
#[derive(Clone, Copy)]
struct Node {
    height: f64,
    /// The land above it with its own, m², the longest way down to it, m, and the height that starts from.
    area: f64,
    long: f64,
    from: f64,
}

impl Above {
    /// The land above the site of `side` patches whose low corner is patch `corner`; what `before` it held goes on coming at the same depth.
    pub(super) fn round(terrain: &Terrain, corner: [i64; 2], side: i64, before: &Self) -> Self {
        let world = terrain.world();
        let step = f64::from(i32::try_from(PATCH_CELLS).unwrap_or(1)) * CELL.value();
        let (out, wide) = (REACH, side + 2 * REACH);
        let at =
            |x: i64, z: i64| CellPos::new((corner[0] + x - out) * PATCH_CELLS, (corner[1] + z - out) * PATCH_CELLS);
        let index = |x: i64, z: i64| {
            let on = (0..wide).contains(&x) && (0..wide).contains(&z);
            usize::try_from(z * wide + x).ok().filter(|_| on)
        };
        let inside = |x: i64, z: i64| (out..out + side).contains(&x) && (out..out + side).contains(&z);
        let mut nodes: Vec<Node> = (0..wide)
            .flat_map(|z| (0..wide).map(move |x| (x, z)))
            .map(|(x, z)| {
                let middle = CellPos::new(at(x, z).x + PATCH_CELLS / 2, at(x, z).z + PATCH_CELLS / 2);
                let units = i32::try_from(world.original_units(middle)).unwrap_or(0);
                let height = f64::from(units) * UNIT.value();
                Node { height, area: step * step, long: 0.0, from: height }
            })
            .collect();
        let mut order: Vec<(i64, i64)> = (0..wide).flat_map(|z| (0..wide).map(move |x| (x, z))).collect();
        let height =
            |nodes: &[Node], (x, z)| index(x, z).and_then(|i| nodes.get(i)).map_or(f64::INFINITY, |n| n.height);
        order.sort_by(|a, b| height(&nodes, *b).total_cmp(&height(&nodes, *a)).then(a.cmp(b)));
        let mut slopes: Vec<Slope> = Vec::new();
        for (x, z) in order.into_iter().filter(|&(x, z)| !inside(x, z)) {
            let Some(node) = index(x, z).and_then(|i| nodes.get(i)).copied() else { continue };
            let ways = (-1..=1).flat_map(|dz| (-1..=1).map(move |dx| (dx, dz))).filter(|&w| w != (0, 0));
            let falls = ways.map(|(dx, dz)| {
                let far = if dx != 0 && dz != 0 { core::f64::consts::SQRT_2 * step } else { step };
                ((node.height - height(&nodes, (x + dx, z + dz))) / far, far, (x + dx, z + dz))
            });
            let Some((fall, far, down)) = falls.reduce(|a, b| if b.0 > a.0 { b } else { a }) else { continue };
            if fall <= 0.0 {
                continue;
            }
            if inside(down.0, down.1) {
                let long = node.long + far;
                let drops = (node.from - height(&nodes, down)) / long;
                gather(&mut slopes, at(down.0, down.1), node.area, slow(long, drops));
            } else if let Some(n) = index(down.0, down.1).and_then(|i| nodes.get_mut(i)) {
                n.area += node.area;
                if node.long + far > n.long {
                    (n.long, n.from) = (node.long + far, node.from);
                }
            }
        }
        slopes.retain(|s| s.area >= LEAST);
        let [land, held, wet] =
            before.slopes.iter().fold([0.0; 3], |[a, h, w], s| [a + s.area, h + s.area * s.holds, w + s.area * s.wet]);
        for s in &mut slopes {
            s.wet = if land > 0.0 { wet / land } else { f64::from(world.moisture(s.at)) / 255.0 };
            s.holds = if land > 0.0 { held / land } else { 0.0 };
        }
        Self { slopes, streams: before.streams.clone() }
    }

    /// Has a stream bring `flow` m³/s in at the patch whose low corner is `at` from now on; none stops it.
    pub(super) fn stream(&mut self, at: CellPos, flow: f64) {
        self.streams.retain(|(there, ..)| *there != at);
        if flow > 0.0 {
            self.streams.push((at, flow, 0.0));
        }
    }

    /// Its water in under `weather` over `dt`, s, onto the site's edge, all along the side of each patch that it comes to; how much, nm on one cell.
    pub(super) fn comes(&mut self, terrain: &mut Terrain, weather: &Weather, dt: f64) -> u64 {
        let cell = CELL.value() * CELL.value();
        let mut all = 0;
        for s in &mut self.slopes {
            let rain = weather.on(s.at).value();
            let soil = terrain.world().kind_at(s.at, terrain.world().solid_units(s.at)).and_then(SoilWater::of);
            let takes = soil.map_or(0.0, |soil| {
                let takes = det::min(rain, soil.intake(s.wet).value());
                s.wet = det::clamp(s.wet + (takes - soil.draining(s.wet).value()) * dt / soil.full().value(), 0.0, 1.0);
                takes
            });
            // Exactly, for a rain that stays as it is over `dt`.
            let (steady, stays) = ((rain - takes) * s.slow, det::exp(-dt / s.slow));
            let after = steady + (s.holds - steady) * stays;
            let gone = det::max(s.holds + (rain - takes) * dt - after, 0.0);
            s.holds = after;
            s.owed += gone * s.area / cell * 1e9;
            all += lay(terrain, s.at, &mut s.owed);
        }
        for (at, flow, owed) in &mut self.streams {
            *owed += *flow * dt / cell * 1e9;
            all += lay(terrain, *at, owed);
        }
        all
    }

    /// The land whose water comes to the site.
    pub(super) fn area(&self) -> f64 {
        self.slopes.iter().map(|s| s.area).sum()
    }
}

/// Lays what is `owed` on the patch at `at`, evenly, whole nanometres to a cell.
fn lay(terrain: &mut Terrain, at: CellPos, owed: &mut f64) -> u64 {
    let count = f64::from(u32::try_from(PATCH_CELLS * PATCH_CELLS).unwrap_or(1));
    let nm = u32::try_from(ticks(*owed / count)).unwrap_or(u32::MAX);
    if nm == 0 {
        return 0;
    }
    let mut cells = 0;
    for z in 0..PATCH_CELLS {
        for x in 0..PATCH_CELLS {
            let cell = CellPos::new(at.x + x, at.z + z);
            let patch = terrain.world().patch(kn_terrain_world::PatchKey::of(cell));
            let stands = patch.and_then(|p| p.puddle_nm(cell)).unwrap_or(0);
            if let Some(now) = stands.checked_add(nm)
                && terrain.set_water(cell, now)
            {
                cells += 1_u32;
            }
        }
    }
    *owed -= f64::from(cells) * f64::from(nm);
    u64::from(cells) * u64::from(nm)
}

/// `area` more of land that comes to the patch `at`, its water `slow` on its way: the slowest of it counts.
fn gather(slopes: &mut Vec<Slope>, at: CellPos, area: f64, slow: f64) {
    if let Some(s) = slopes.iter_mut().find(|s| s.at == at) {
        s.area += area;
        s.slow = det::max(s.slow, slow);
    } else {
        slopes.push(Slope { at, area, slow, wet: 0.0, holds: 0.0, owed: 0.0 });
    }
}

/// The store's constant for land whose farthest water comes `long` m down a mean slope of `falls`, s.
fn slow(long: f64, falls: f64) -> f64 {
    let minutes = 0.0195 * det::pow(long, 0.77) * det::pow(det::max(falls, FLATTEST), -0.385);
    det::max(0.6 * 60.0 * minutes, 1.0)
}

/// How long Kirpich gives water over `long` at a slope of `falls`, for the tests.
#[cfg(test)]
pub(super) fn takes(long: kn_units::Meters, falls: f64) -> f64 {
    slow(long.value(), falls)
}
