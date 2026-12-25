//! Rows that take steps of their own. A tick's steps are as short as its fastest wave asks, and that is a pool's or a chute's: of a
//! site's running water one cell in fifty needs them, and the rest stood by for them. So a tick is taken in one step over the
//! rows whose water allows it, and then in the steps they need over the others, each run of those with a few calm rows round
//! it (local time steps as Osher & Sanders, *Mathematics of Computation* 41, 1983, and Sanders, *Journal of Hydraulic Research* 46,
//! 2008, take them, by rows).
//!
//! The faces between two parts of the window are worked out once, by the long step. What goes through them is taken off its
//! giver and given to the other side in whole nanometres then and there, so no water is made or lost. The rows that step
//! after it feel it come by even shares: their depth is their count and what is `late`, and what pushes through those faces
//! is the long step's mean.

use core::ops::Range;

use wide::f64x4;

use super::band::Rings;
use super::flow::{Flux, G};
use super::push::Step;
use super::sheet::{Sheet, Water, stands};
use super::wide::{LANES, count};
use super::window::{Ground, NM, Runoff};

/// The share of a cell the fastest wave may cross in a step, over both directions together.
pub(super) const COURANT: f64 = 0.45;
/// The most steps in a tick: past them the flow would cross 60 m of ground in a second, which no water here does.
pub(super) const MOST: u32 = 512;
/// The rows round one that needs short steps that take them too: the faces past them take their fluxes from four rows on
/// either side, all of which allow the long step, and a wave crosses less than half a row in a step.
const ROUND: usize = 6;

/// What goes through a row of faces along z in a step: the mean of its fluxes, and the whole nanometres.
#[derive(Clone, Debug)]
pub(super) struct Crossing {
    pub(super) flux: Vec<Flux>,
    pub(super) nm: Vec<f64x4>,
}

/// The faces that end a part of the window where another part has stepped: their fluxes; and what of the water its row there
/// has been given or has given is still to come, nm, by the share of it that is so as a step begins and as it ends.
#[derive(Clone, Debug)]
pub(super) struct Meet {
    pub(super) flux: Vec<Flux>,
    late: Vec<f64x4>,
    left: [f64; 2],
}

/// Rows of the sheet that take a step together, those before them and after them stepping by themselves.
#[derive(Clone, Debug)]
pub(super) struct Part {
    pub(super) rows: Range<usize>,
    pub(super) step: Step,
    pub(super) meets: [Option<Meet>; 2],
}

impl Part {
    /// `rows`, for a step of `dt` seconds of `run` over ground of Manning's roughness `n`.
    pub(super) fn new(rows: Range<usize>, run: &Runoff, dt: f64, n: f64) -> Self {
        Self { rows, step: Step { r: dt / run.cell, drag: dt * G * n * n }, meets: [None, None] }
    }

    /// What is known of the faces from row `r` to the next.
    pub(super) fn at(&self, r: usize) -> Option<&Meet> {
        let [low, high] = &self.meets;
        low.as_ref().filter(|_| r + 1 == self.rows.start).or(high.as_ref().filter(|_| r + 1 == self.rows.end))
    }

    /// Whether row `r` is another part's that has stepped.
    pub(super) fn past(&self, r: usize) -> bool {
        let [low, high] = &self.meets;
        low.is_some() && r < self.rows.start || high.is_some() && r >= self.rows.end
    }

    /// What is still to come of block `i` of row `r`'s water as the step ends, nm.
    pub(super) fn late(&self, r: usize, i: usize) -> f64x4 {
        self.owed(r, i, 1)
    }

    fn owed(&self, r: usize, i: usize, end: usize) -> f64x4 {
        let ends = [self.rows.start, self.rows.end - 1];
        let mut all = f64x4::ZERO;
        for meet in self.meets.iter().zip(ends).filter(|(_, at)| *at == r).filter_map(|(meet, _)| meet.as_ref()) {
            let share = meet.left.get(end).copied().unwrap_or(0.0);
            all += meet.late.get(i).copied().unwrap_or(f64x4::ZERO) * f64x4::splat(share);
        }
        all
    }
}

/// Rows with steps of their own, and the time they have to go, s.
type Live = (Part, f64);

impl Sheet {
    /// The runs of rows that a step of `dt` seconds is too long for, each with the calm ones round it, where they hold no more than
    /// half of the water that runs: past that the rest is not worth a step of its own.
    fn reaches(&self, cell: f64, dt: f64) -> Option<Vec<Range<usize>>> {
        let end = self.grid.size[1] + 1;
        let mut all: Vec<Range<usize>> = Vec::new();
        for r in (1..end).filter(|&r| Self::stride(self.fast(r), cell, COURANT) < dt) {
            let rows = r.saturating_sub(ROUND).max(1)..(r + ROUND + 1).min(end);
            match all.last_mut() {
                // Calm rows between two runs are a part of their own only where they are enough for it.
                Some(last) if rows.start < last.end + ROUND => last.end = rows.end,
                _ => all.push(rows),
            }
        }
        for run in &mut all {
            if run.start <= ROUND {
                run.start = 1;
            }
            if run.end + ROUND > end {
                run.end = end;
            }
        }
        let held: u32 = all.iter().map(|rows| self.running(rows.clone())).sum();
        (held * 2 <= self.running(1..end)).then_some(all)
    }
}

impl Runoff {
    /// The last `time` seconds of a tick over `ground`, the rows that allow it in one step and the others in theirs, of water
    /// that `sheet` holds as it stands. `false`, and nothing done, where most of it needs the short steps.
    pub(super) fn apart(&mut self, sheet: &mut Sheet, rings: &mut Vec<Rings>, ground: &Ground<'_>, time: f64) -> bool {
        let Some(reaches) = sheet.reaches(self.cell, time) else { return false };
        let mut calm = Vec::with_capacity(reaches.len() + 1);
        let mut at = 1;
        for rows in &reaches {
            calm.push(at..rows.start);
            at = rows.end;
        }
        calm.push(at..self.size[1] + 1);
        let long = |rows: &Range<usize>| Part::new(rows.clone(), self, time, ground.roughness);
        let parts: Vec<Part> = calm.iter().map(long).collect();
        let crossed = self.pour(sheet, rings, &parts);
        let mut live: Vec<Live> = Vec::with_capacity(reaches.len());
        for (n, rows) in reaches.into_iter().enumerate() {
            let (before, after) =
                (crossed.get(n).and_then(|c| c[1].as_ref()), crossed.get(n + 1).and_then(|c| c[0].as_ref()));
            let ends = [(before, rows.start, rows.start - 1, 1.0), (after, rows.end - 1, rows.end, -1.0)];
            let mut part = Part::new(rows, self, time, ground.roughness);
            part.meets = ends.map(|(crossing, own, past, way)| {
                let crossing = crossing?;
                self.midway(sheet, past);
                Some(self.cross(crossing, own, way))
            });
            live.push((part, time));
        }
        for _ in 0..MOST {
            live = live.into_iter().filter_map(|live| self.ready(sheet, live, ground, time)).collect();
            let (parts, left): (Vec<Part>, Vec<f64>) = live.into_iter().unzip();
            if parts.is_empty() {
                break;
            }
            self.pour(sheet, rings, &parts);
            live = parts.into_iter().zip(left).collect();
        }
        true
    }

    /// Takes up the water of `live`'s rows as it stands, and sets its next step of a tick's last `time` seconds; none where it
    /// has come to the tick's end or none runs.
    fn ready(&self, sheet: &mut Sheet, live: Live, ground: &Ground<'_>, time: f64) -> Option<Live> {
        let (mut part, left) = live;
        if left <= 0.0 {
            return None;
        }
        let fastest = sheet.take(self, ground.heights, part.rows.clone())?;
        let dt = left / libm::ceil(left / Sheet::stride(fastest, self.cell, COURANT)).max(1.0);
        part.step = Part::new(part.rows.clone(), self, dt, ground.roughness).step;
        part.meets.iter_mut().flatten().for_each(|meet| meet.left = [left / time, (left - dt) / time]);
        for r in [part.rows.start, part.rows.end - 1] {
            sheet.alter(r, |i, cells, water| {
                let h = (water.h + part.owed(r, i, 0) / f64x4::splat(NM)).fast_max(f64x4::ZERO);
                Water { h, w: h + cells.bed, ..water }
            });
        }
        Some((part, left - dt))
    }

    /// Gives row `r` what went through the faces beside it, `way` of it coming in; and the faces as the row then meets them.
    fn cross(&mut self, crossing: &Crossing, r: usize, way: f64) -> Meet {
        let nx = self.size[0];
        let row = self.water.get_mut((r - 1) * nx..r * nx).unwrap_or_default();
        for (cells, nm) in row.chunks_mut(LANES).zip(crossing.nm.iter().skip(1)) {
            for (cell, nm) in cells.iter_mut().zip(nm.to_array()) {
                let all = f64::from(*cell) + way * nm;
                let held = all.min(f64::from(u32::MAX));
                self.left.water += u64::from(count(all - held));
                *cell = count(held);
            }
        }
        let late = crossing.nm.iter().map(|&nm| nm * f64x4::splat(-way)).collect();
        Meet { flux: crossing.flux.clone(), late, left: [1.0, 0.0] }
    }

    /// Leaves `sheet`'s row `r`, which has stepped, half way from where it was to where it is.
    fn midway(&self, sheet: &mut Sheet, r: usize) {
        let nx = self.size[0];
        let (water, moving) = (super::sheet::row(&self.water, r - 1, nx), super::sheet::row(&self.moving, r - 1, nx));
        let half = |a: f64x4, b: f64x4| f64x4::splat(0.5) * (a + b);
        sheet.alter(r, |i, cells, was| {
            let (now, _) = stands((water, moving), i, cells.bed);
            Water { h: half(was.h, now.h), u: half(was.u, now.u), v: half(was.v, now.v), w: half(was.w, now.w) }
        });
    }
}
