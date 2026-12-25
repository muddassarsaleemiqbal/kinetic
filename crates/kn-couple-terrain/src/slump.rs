//! A bank that slips along a round surface deep in its clay (`terrain.md` §3.13): its head goes down, leaving a bare step, and its toe comes up and out over what lies before it.
//!
//! - **Until it goes** rain fills the ground behind the bank, and the water stands the higher the further back, as it seeps out at the toe (Dupuit). The worst circle under it is looked for as the water rises
//!   ([`Bank::worst`]).
//! - **As it goes** the ground over the circle turns, held by what strength the clay on it has left ([`Turn`]). Twenty times a second the ground is made what that leaves: cut where it has gone down, and laid down loose where it has
//!   come up, every tick of it. The clay is broken up by that where it moves; what stands on it goes with the ground's surface.
//! - **It stops** when its head has come down so far that it no longer drives its toe.

use kn_math::DVec3;
use kn_terrain::{Commit, Edit};
use kn_terrain_soil::{Balance, Bank, Circle, Holds, Ledger, SoilKind, Turn};
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::cutter::{f64_of, whole};
use crate::landslide::{Going, float, ticks};

/// How often the ground is made what the turn leaves, steps; and how much more rain, s, the worst circle is looked for after.
const EVERY: u32 = 12;
const LOOKS: f64 = 4.0 * 3_600.0;
/// How far in from each side of its width it goes down and up less, of that.
const ENDS: f64 = 0.15;

/// A piece of bank that may slip.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clay {
    /// Its soil.
    pub soil: Holds,
    /// The shares of its cohesion and its friction that are left once it slips.
    pub left: [f64; 2],
    /// How fast water goes through it.
    pub lets: MetersPerSecond,
    /// The share of it that water fills as it rises.
    pub pores: f64,
}

/// Where it lies: a strip of ground that goes up the bank.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strip {
    /// Its corner, at the low end, on its lesser side.
    pub from: CellPos,
    /// The way up the bank, a cell's step along x or z.
    pub up: [i64; 2],
    /// How many cells it is long and wide.
    pub long: i64,
    /// Its width.
    pub wide: i64,
    /// Between how far along it, m, a slip may come out at the bank's toe, and go in at its head.
    pub toes: [f64; 2],
    /// The heads.
    pub heads: [f64; 2],
    /// Where along it the ground water seeps out at the bank's toe, and how high the ground is there, m.
    pub seeps: [f64; 2],
}

impl Strip {
    /// The cell `n` along it and `m` across.
    fn cell(&self, n: i64, m: i64) -> CellPos {
        let [x, z] = self.up;
        CellPos::new(self.from.x + x * n + z.abs() * m, self.from.z + z * n + x.abs() * m)
    }

    /// How far along it cell `n`'s middle is, m.
    fn along(n: i64) -> f64 {
        (f64_of(n) + 0.5) * CELL.value()
    }

    /// The share of its fall and rise at `m` across it: all in the middle, none at its sides.
    fn share(&self, m: i64) -> f64 {
        let away = f64_of((m).min(self.wide - 1 - m)) / (ENDS * f64_of(self.wide));
        let t = away.clamp(0.0, 1.0);
        t * t * (3.0 - 2.0 * t)
    }
}

/// How far it has come.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
enum Stage {
    #[default]
    Stands,
    /// It slips on a circle, the ground's own heights along it as it began, and how far each of them has been changed so far, m.
    Slips(Circle, Turn, Vec<f64>, Vec<f64>),
    Lies,
}

/// The bank.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slump {
    id: u32,
    clay: Clay,
    strip: Strip,
    /// How high the water stands at the strip's far end over its toe, m.
    pub water: f64,
    /// The worst circle, and how many times over it holds.
    worst: Option<(Circle, f64)>,
    /// The rain since that was looked for, s.
    since: f64,
    stage: Stage,
    steps: u32,
    balance: [f64; 3],
    soil: Ledger,
}

impl Slump {
    /// The bank numbered `id` in the terrain's commits, water standing `water` high at its far end.
    #[must_use]
    pub fn new(id: u32, clay: Clay, strip: Strip, water: Meters) -> Self {
        let (soil, balance) = (Ledger::new(), [0.0; 3]);
        Self {
            id,
            clay,
            strip,
            water: water.value(),
            worst: None,
            since: LOOKS,
            stage: Stage::Stands,
            steps: 0,
            balance,
            soil,
        }
    }

    /// How far it has come.
    #[must_use]
    pub const fn going(&self) -> Going {
        match self.stage {
            Stage::Stands => Going::Stands,
            Stage::Slips(..) => Going::Runs,
            Stage::Lies => Going::Lies,
        }
    }

    /// How many times over it holds, as last looked for.
    #[must_use]
    pub fn holds(&self) -> Option<f64> {
        self.worst.map(|(_, safe)| safe)
    }

    /// The circle it slips on, and how far it has turned.
    #[must_use]
    pub const fn slips(&self) -> Option<(Circle, Turn)> {
        if let Stage::Slips(circle, turn, ..) = &self.stage { Some((*circle, *turn)) } else { None }
    }

    /// How fast the ground at the point `(x, z)` goes along with it, level, m/s: none where it does not slip.
    #[must_use]
    pub fn moves(&self, x: f64, z: f64) -> DVec3 {
        let Stage::Slips(circle, turn, tops, _) = &self.stage else { return DVec3::ZERO };
        let at = CellPos::under(Meters::new(x), Meters::new(z));
        let (dx, dz, [ux, uz]) = (at.x - self.strip.from.x, at.z - self.strip.from.z, self.strip.up);
        let (n, m) = (dx * ux + dz * uz, dx * uz.abs() + dz * ux.abs());
        let along = Strip::along(n);
        if !(0..self.strip.wide).contains(&m) || !turn.reach(circle, |x| between(tops, x)).contains(&along) {
            return DVec3::ZERO;
        }
        let high = turn.lies(circle, |x| between(tops, x), along);
        let up = DVec3::new(f64_of(ux), 0.0, f64_of(uz));
        up * (turn.rate * (high - circle.middle[1]) * self.strip.share(m))
    }

    /// The soil on its way from its head to its toe.
    #[must_use]
    pub const fn carried(&self) -> Ledger {
        self.soil
    }

    /// The ground's mean height over its width, along it.
    fn tops(&self, ground: &Ground) -> Vec<f64> {
        let high = |cell: CellPos| f64_of(ground.solid_units(cell)) * UNIT.value() + ground.loose_deep(cell).value();
        // Its middle half, a metre apart: its sides stay behind.
        let across = || (self.strip.wide / 4..self.strip.wide - self.strip.wide / 4).step_by(8);
        let count = f64_of(i64::try_from(across().count()).unwrap_or(1).max(1));
        (0..self.strip.long).map(|n| across().map(|m| high(self.strip.cell(n, m))).sum::<f64>() / count).collect()
    }

    /// How far it goes on behind where its water seeps out, m.
    fn behind(&self) -> f64 {
        (f64_of(self.strip.long) * CELL.value() - self.strip.seeps[0]).max(CELL.value())
    }

    /// `f` of the bank's section, its ground's heights along it `top`.
    fn section<T>(&self, top: &dyn Fn(f64) -> f64, f: impl FnOnce(&Bank<'_>) -> T) -> T {
        let ([at, toe], long) = (self.strip.seeps, self.behind());
        // Dupuit's parabola up from where it seeps out.
        let table = |x: f64| toe + self.water * libm::sqrt(((x - at) / long).max(0.0));
        let soil = |_: f64, _: f64| self.clay.soil;
        f(&Bank { top, table: &table, pool: f64::MIN, soil: &soil })
    }

    /// `dt` of `rain` on the ground behind it.
    pub fn rains(&mut self, rain: MetersPerSecond, dt: Seconds) {
        let long = self.behind();
        // What comes down less what seeps out, `K H² / L²`, fills the pores under a parabola, two thirds as high in the mean as at its far end.
        let seeps = self.clay.lets.value() * (self.water / long) * (self.water / long);
        self.water = (self.water + 1.5 * (rain.value() - seeps) / self.clay.pores * dt.value()).max(0.0);
        self.since += dt.value();
    }

    /// `dt` of its turning.
    pub fn step(&mut self, dt: Seconds) {
        let [holds, drives, mass] = self.balance;
        if let Stage::Slips(circle, turn, ..) = &mut self.stage {
            turn.step(circle, &Balance { holds, drives, mass }, dt.value());
        }
    }

    /// Takes in the soil the terrain cut for its number.
    pub fn fill(&mut self, id: u32, soil: &mut Ledger) -> bool {
        id == self.id && self.soil.absorb(soil)
    }

    /// Its own changes to the ground.
    pub fn commits(&mut self, ground: &Ground) -> Vec<Commit> {
        if self.stage == Stage::Stands && self.since >= LOOKS {
            self.since = 0.0;
            let tops = self.tops(ground);
            let top = |x: f64| between(&tops, x);
            self.worst = self.section(&top, |bank| bank.worst(self.strip.toes, self.strip.heads));
            if let Some((circle, safe)) = self.worst
                && safe < 1.0
            {
                let none = vec![0.0; tops.len()];
                self.stage = Stage::Slips(circle, Turn::default(), tops, none);
                self.steps = 0;
            }
        }
        if !matches!(self.stage, Stage::Slips(..)) {
            return Vec::new();
        }
        let Stage::Slips(circle, turn, tops, moved) = core::mem::take(&mut self.stage) else { return Vec::new() };
        let due = self.steps.is_multiple_of(EVERY);
        self.steps = self.steps.wrapping_add(1);
        if !due {
            self.stage = Stage::Slips(circle, turn, tops, moved);
            return Vec::new();
        }
        let before = |x: f64| between(&tops, x);
        let now = |x: f64| turn.lies(&circle, before, x);
        let Balance { holds, drives, mass } = self.section(&now, |bank| bank.balance(&circle, self.clay.left));
        self.balance = [holds, drives, mass];
        let done = turn.angle > 0.0 && turn.rate <= 0.0 && drives <= holds;
        let next: Vec<f64> = (0..).zip(&tops).map(|(n, top)| now(Strip::along(n)) - top).collect();
        let edits = self.changes(&moved, &next, done);
        // What was cut comes to it with the terrain's step.
        self.stage = if done && edits.is_empty() && self.soil.total() == 0 {
            Stage::Lies
        } else {
            Stage::Slips(circle, turn, tops, next)
        };
        edits
    }

    /// The cuts and the soil laid down that take the ground from `was` to `next`, m along it over how it began; all that is left where it is `done`.
    fn changes(&mut self, was: &[f64], next: &[f64], done: bool) -> Vec<Commit> {
        let rows = || (0..).zip(was.iter().zip(next)).map(|(n, (was, next))| (n, next - was));
        let wide = 0..self.strip.wide;
        let mut edits = Vec::new();
        // By how far it has gone down in all, so that what a twentieth of a second leaves of a unit is cut in the next.
        for (n, (was, next)) in (0..).zip(was.iter().zip(next)).filter(|(_, (was, next))| next < was) {
            for m in wide.clone() {
                let down = |high: &f64| whole(-high * self.strip.share(m) / UNIT.value());
                let units = down(next) - down(was);
                if units > 0 {
                    edits.push(Edit::Cut { cell: self.strip.cell(n, m), units });
                }
            }
        }
        // What it holds goes to where the ground comes up; once it lies, to where it has come up.
        let rises = |(n, by): (i64, f64)| {
            let at = usize::try_from(n).ok().and_then(|n| next.get(n)).copied().unwrap_or(0.0);
            (n, if done { at.max(0.0) } else { by.max(0.0) })
        };
        let rises: Vec<(i64, f64)> = rows().map(rises).filter(|(_, by)| *by > 0.0).collect();
        let across: f64 = wide.clone().map(|m| self.strip.share(m)).sum();
        let mut left = rises.iter().map(|(_, by)| by).sum::<f64>() * across;
        let mut soil = core::mem::take(&mut self.soil);
        for (n, m, by) in rises.iter().flat_map(|&(n, by)| wide.clone().map(move |m| (n, m, by))) {
            let part = by * self.strip.share(m);
            if part <= 0.0 || soil.total() == 0 {
                continue;
            }
            let some = if left > 1.5 * part { ticks(part / left * float(soil.total())) } else { soil.total() };
            let some = soil.take(some.min(soil.total()));
            left -= part;
            let cell = self.strip.cell(n, m);
            for kind in SoilKind::ALL {
                if let Ok(ticks) = u32::try_from(some.ticks(kind))
                    && ticks > 0
                {
                    edits.push(Edit::Deposit { cell, kind, ticks });
                }
            }
        }
        // What nothing came up for stays with it until something does.
        let _ = self.soil.absorb(&mut soil);
        (0..).zip(edits).map(|(sub, edit)| Commit { body: self.id, sub, edit }).collect()
    }
}

/// The height `x` along of a ground whose cells' middles stand at `tops`.
fn between(tops: &[f64], x: f64) -> f64 {
    let at = (x / CELL.value() - 0.5).max(0.0);
    let low = usize::try_from(whole(at)).unwrap_or(0).min(tops.len().saturating_sub(1));
    let part = (at - f64_of(i64::try_from(low).unwrap_or(0))).clamp(0.0, 1.0);
    let first = tops.get(low).copied().unwrap_or(0.0);
    first + (tops.get(low + 1).copied().unwrap_or(first) - first) * part
}

#[cfg(test)]
mod tests;
