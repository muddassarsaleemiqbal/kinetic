//! A tick: the water moved in steps its fastest wave cannot cross half a cell in, its soil with it, then the bed cut and
//! laid. Each step is Heun's: the fluxes where the water stands, those where they would leave it, and the mean of the two.
//! One Euler step feeds a slow wave, a pit's slosh above all, faster than anything here damps it.

use libm::sqrt;

use super::pour::whole;
use super::sheet::Sheet;
use super::soil::{Moved, Over};
use super::window::{FILM, Ground, NM, Runoff, TICK_RATE};

/// The share of a cell the fastest wave may cross in a step, over both directions together.
const COURANT: f64 = 0.45;
/// The most steps in a tick: past them the flow would cross 60 m of ground in a second, which no water here does.
const MOST: u32 = 512;

impl Runoff {
    /// One tick over `ground`: the water runs, then cuts and lays soil. What it moved, by cell and kind in that order.
    pub fn tick(&mut self, ground: &Ground<'_>) -> Vec<Moved> {
        let whole_tick = 1.0 / f64::from(TICK_RATE);
        let mut left = whole_tick;
        for _ in 0..MOST {
            let Some(sheet) = Sheet::new(self.size, self.edges, (ground.heights, &self.water, &self.moving)) else {
                break;
            };
            // Even steps to the tick's end, none longer than the waves allow.
            let steps = libm::ceil(left / sheet.stride(self.cell, COURANT)).max(1.0);
            let dt = left / steps;
            self.run(ground.roughness, &sheet, dt);
            left -= dt;
            if steps <= 1.0 {
                break;
            }
        }
        self.scour(ground, whole_tick)
    }

    /// One step of `dt` s over `sheet`, the bed's roughness `n`.
    fn run(&mut self, n: f64, sheet: &Sheet, dt: f64) {
        let r = dt / self.cell;
        let now = sheet.faces();
        let mut then = sheet.clone();
        then.h = sheet.drained(&now, r);
        then.v = sheet.pushed(&now, &then.h, (r, dt, n));
        let faces = now.mean(&then.faces());
        self.pour(sheet, &faces, r);
        let after: Vec<f64> = sheet.cells.iter().map(|&i| f64::from(self.water(i)) / NM).collect();
        for (&i, v) in sheet.cells.iter().zip(sheet.pushed(&faces, &after, (r, dt, n))) {
            if let Some(m) = self.moving.get_mut(i) {
                *m = v;
            }
        }
    }

    /// Cuts the bed under running water and lets down what the water cannot hold, over `dt` s.
    fn scour(&mut self, ground: &Ground<'_>, dt: f64) -> Vec<Moved> {
        let area = self.cell * self.cell;
        let mut moved = Vec::new();
        for i in 0..self.water.len() {
            let Some(load) = self.load.get(i).copied() else { continue };
            let nm = self.water(i);
            let held: f64 = load.iter().map(|&t| f64::from(t)).sum::<f64>() * self.tick;
            if nm <= FILM && held <= 0.0 {
                continue;
            }
            let [u, v] = self.velocity(i);
            let over = Over { h: f64::from(nm) / NM, speed: sqrt(u * u + v * v), n: ground.roughness };
            let density = if nm > 0 { held / (over.h * area) } else { f64::MAX };
            let Some(owed) = self.owed.get_mut(i) else { continue };
            let Some(carries) = self.load.get_mut(i) else { continue };
            for (kind, ((o, t), soil)) in owed.iter_mut().zip(carries.iter_mut()).zip(ground.kinds).enumerate() {
                let share = if held > 0.0 { f64::from(*t) * self.tick / held } else { 0.0 };
                *o -= over.drops(soil.fall, density, share).min(f64::MAX) * area * dt / self.tick;
                let mut most = 0;
                if let Some((top, ticks)) = ground.soils.get(i).copied().flatten()
                    && top == kind
                {
                    *o += over.cuts(*soil, density, dt) * area * dt / self.tick;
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
        moved
    }
}

/// A count within a `u32`'s range as a double.
fn signed(n: i64) -> f64 {
    let size = f64::from(u32::try_from(n.unsigned_abs()).unwrap_or(u32::MAX));
    if n < 0 { -size } else { size }
}
