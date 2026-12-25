//! The bed under the water: cut where it runs fast enough, laid where it holds more than it can carry.

use libm::sqrt;
use rayon::prelude::*;

use super::sheet::row;
use super::soil::{Erodible, KINDS, Moved, Over, reach, splashed};
use super::wide::LANES;
use super::window::{FILM, Ground, NM, Runoff, Top};

/// The soil in the water of a row of cells, ticks by kind, and the parts of a tick each cell has yet to come to.
type Soils<'a> = (&'a mut [[u32; KINDS]], &'a mut [[f64; KINDS]]);

/// Fewer rows of the window than this are done sooner by one thread than handed round.
const FEW: usize = 64;

/// A cell's water: how much, nm, how fast along x and z, m/s, how much was let onto it since the last tick, m, and the rain
/// falling on it, m/s.
#[derive(Clone, Copy, Debug)]
struct Wet {
    nm: u32,
    v: [f64; 2],
    fed: f64,
    rain: f64,
    /// How deep that reaches, m.
    reach: f64,
    /// Whether its soil may be loosened: water ran on it as the tick began, or films loosen soil too.
    ran: bool,
}

/// What cutting and laying goes by: the ground, the tick's length, s, a cell's area, m², and what a tick of soil weighs, kg.
#[derive(Clone, Copy, Debug)]
struct Bed<'a> {
    ground: &'a Ground<'a>,
    size: [usize; 2],
    dt: f64,
    cell: f64,
    tick: f64,
}

impl Runoff {
    /// Cuts the bed under running water and lets down what the water cannot hold, over `dt` s; and whether each row's water
    /// still holds any. `ran` gives the cells of a row that water ran on as the tick began, a bit each from the fifth on.
    pub(super) fn scour<'a>(
        &mut self,
        ground: &Ground<'_>,
        dt: f64,
        ran: impl Fn(usize) -> &'a [u64] + Sync,
    ) -> (Vec<Moved>, Vec<bool>) {
        let bed = Bed { ground, size: self.size, dt, cell: self.cell, tick: self.tick };
        let nx = self.size[0].max(1);
        let (water, moving, fed) = (&self.water, &self.moving, &self.fed);
        let slow = Over::slow(ground.least, ground.roughness);
        let one = |(z, (load, owed)): (usize, Soils<'_>)| {
            let (mut moved, mut muddy, ran) = (Vec::new(), false, ran(z));
            // The rain is much the same from cell to cell, and how deep it reaches takes a power.
            let mut falls = (0.0, 0.0);
            let row = row(water, z, nx).iter().zip(row(moving, z, nx)).zip(row(fed, z, nx));
            for (x, ((((&nm, &v), &fed), load), owed)) in row.zip(load).zip(owed).enumerate() {
                let i = z * nx + x;
                let fed = if fed == 0 { 0.0 } else { f64::from(fed) / NM };
                let clear = load.iter().fold(0, |all, &t| all | t) == 0;
                if nm <= FILM && clear && (fed <= 0.0 || ground.rain.is_empty()) {
                    continue;
                }
                let at = x + LANES;
                let ran = ground.films || ran.get(at / 64).is_some_and(|word| word >> (at % 64) & 1 == 1);
                if clear && !ran {
                    // Nothing to let down, and no soil to loosen.
                    if nm == 0 {
                        *owed = [0.0; KINDS];
                    }
                    continue;
                }
                let rain = ground.rain.get(i).copied().unwrap_or(0.0);
                if rain != falls.0 {
                    falls = (rain, reach(rain));
                }
                let reach = falls.1;
                if clear && nm > FILM && f64::from(nm) / NM >= reach && v[0] * v[0] + v[1] * v[1] < slow {
                    // Clear water too slow to cut and too deep for the rain to loosen anything under.
                    continue;
                }
                bed.settle(i, Wet { nm, v, fed, rain, reach, ran }, (load, owed), &mut moved);
                muddy |= load.iter().any(|&t| t > 0);
            }
            (moved, muddy)
        };
        let rows = self.load.par_chunks_mut(nx).zip(self.owed.par_chunks_mut(nx)).enumerate();
        let least = if self.size[1] < FEW { usize::MAX } else { 1 };
        let (moved, muddy): (Vec<Vec<Moved>>, Vec<bool>) = rows.with_min_len(least).map(one).unzip();
        self.fed.fill(0);
        (moved.concat(), muddy)
    }
}

impl Bed<'_> {
    /// Cuts and lays on cell `i` under its water.
    fn settle(
        &self,
        i: usize,
        Wet { nm, v: [u, v], fed, rain, reach, ran }: Wet,
        (load, owed): (&mut [u32; KINDS], &mut [f64; KINDS]),
        moved: &mut Vec<Moved>,
    ) {
        let (ground, dt, area) = (self.ground, self.dt, self.cell * self.cell);
        let held: f64 = load.iter().map(|&t| f64::from(t)).sum::<f64>() * self.tick;
        let over = Over::of(f64::from(nm) / NM, sqrt(u * u + v * v), ground.roughness);
        let density = if nm > 0 { held / (over.h * area) } else { f64::MAX };
        // The soil is asked for only where something may loosen it: most water stands, or runs too slowly to.
        let splashes = over.h < reach;
        let cuts = over.shear > ground.least && over.takes(density);
        let top = if ran && (splashes || cuts) { (ground.soils)(i, cuts) } else { None };
        let splash = if splashes {
            let of = top.and_then(|t| ground.kinds.get(t.kind)).copied().unwrap_or_default();
            splashed(of, (rain, self.slope(i), over.h / reach))
        } else {
            0.0
        };
        for (kind, ((o, t), soil)) in owed.iter_mut().zip(load.iter_mut()).zip(ground.kinds).enumerate() {
            let share = if held > 0.0 { f64::from(*t) * self.tick / held } else { 0.0 };
            *o -= over.drops(soil.fall, (density, splash), share).min(f64::MAX) * area * dt / self.tick;
            let mut most = 0;
            if let Some(Top { ticks, stands: [rill, critical], .. }) = top.filter(|t| t.kind == kind) {
                let soil = Erodible { rill: soil.rill * rill, critical: soil.critical * critical, ..*soil };
                *o += (over.cuts(soil, density, dt) * dt + splash * fed) * area / self.tick;
                most = ticks;
            }
            // Dry ground keeps nothing in suspension: what is left comes down now.
            let due = if nm == 0 { -i64::from(*t) } else { whole(*o) };
            let ticks = due.clamp(-i64::from(*t), i64::from(most.min(u32::MAX - *t)));
            *o = if nm == 0 || ticks != due { 0.0 } else { *o - signed(ticks) };
            if ticks != 0 {
                *t = u32::try_from(i64::from(*t) + ticks).unwrap_or(0);
                moved.push(Moved { cell: i, kind, ticks: -ticks });
            }
        }
    }

    /// The sine of the angle the ground falls at on cell `i`, over the cells each side of it.
    fn slope(&self, i: usize) -> f64 {
        let [nx, nz] = self.size;
        let (x, z) = (i % nx.max(1), i / nx.max(1));
        let high = |x: usize, z: usize| self.ground.heights.get(z * nx + x).copied().unwrap_or(0.0);
        let along = |at: usize, n: usize, high: &dyn Fn(usize) -> f64| {
            let (low, up) = (at.saturating_sub(1), (at + 1).min(n.saturating_sub(1)));
            let cells = f64::from(u32::try_from(up - low).unwrap_or(1)).max(1.0);
            (high(up) - high(low)) / (cells * self.cell)
        };
        let (gx, gz) = (along(x, nx, &|x| high(x, z)), along(z, nz, &|z| high(x, z)));
        let square = gx * gx + gz * gz;
        sqrt(square / (1.0 + square))
    }
}

/// A signed count of whole units in `x` (rounded towards none), within a `u32`'s range.
fn whole(x: f64) -> i64 {
    if x.abs() < 1.0 {
        return 0;
    }
    let size = libm::floor(x.abs()).min(4_294_967_295.0);
    let count = i64::try_from(super::wide::whole(size)).unwrap_or(0);
    if x < 0.0 { -count } else { count }
}

/// A count within a `u32`'s range as a double.
fn signed(n: i64) -> f64 {
    let size = f64::from(u32::try_from(n.unsigned_abs()).unwrap_or(u32::MAX));
    if n < 0 { -size } else { size }
}
