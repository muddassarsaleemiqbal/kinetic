//! A tick: the water moved in steps its fastest wave cannot cross half a cell in, its soil with it, then the bed cut and
//! laid (`scour.rs`). Each step is Heun's: the fluxes where the water stands, those where they would leave it, and the mean of the two.
//! One Euler step feeds a slow wave, a pit's slosh above all, faster than anything here damps it.

use super::flow::G;
use super::push::Step;
use super::sheet::Sheet;
use super::soil::Moved;
use super::window::{Ground, Runoff, TICK_RATE};

/// The share of a cell the fastest wave may cross in a step, over both directions together.
const COURANT: f64 = 0.45;
/// The most steps in a tick: past them the flow would cross 60 m of ground in a second, which no water here does.
const MOST: u32 = 512;

impl Runoff {
    /// One tick over `ground`: the water runs, then cuts and lays soil. What it moved, by cell and kind in that order.
    pub fn tick(&mut self, ground: &Ground<'_>) -> Vec<Moved> {
        let whole_tick = 1.0 / f64::from(TICK_RATE);
        let mut left = whole_tick;
        let mut sheet = core::mem::take(&mut self.sheet);
        let mut rings = core::mem::take(&mut sheet.rings);
        // Which cells water ran on as the tick began.
        let mut ran: Option<Vec<u64>> = None;
        for _ in 0..MOST {
            let fastest = sheet.load(self, ground.heights);
            ran.get_or_insert_with(|| sheet.wet.clone());
            let Some(fastest) = fastest else { break };
            // Even steps to the tick's end, none longer than the waves allow.
            let steps = libm::ceil(left / Sheet::stride(fastest, self.cell, COURANT)).max(1.0);
            let dt = left / steps;
            let n = ground.roughness;
            self.pour(&sheet, &mut rings, Step { r: dt / self.cell, drag: dt * G * n * n });
            left -= dt;
            if steps <= 1.0 {
                break;
            }
        }
        sheet.rings = rings;
        let (moved, muddy) = self.scour(ground, whole_tick, |z| {
            super::sheet::row(ran.as_deref().unwrap_or_default(), z + 1, sheet.grid.words)
        });
        sheet.muddy = muddy;
        self.sheet = sheet;
        moved
    }
}
