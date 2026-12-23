//! A load under a tarpaulin, tied down along its hem and driven into the wind (`docs/catalogue/body.md`, `fabric_cover`; the cloth is [`crate::fabric`]).
//!
//! - **The wind** does not press on a covered load, it pulls: it leaves the front edge of the box in eddies, and under them its top and its sides stand in suction. Cook's and EN 1991-1-4's figures for such boxes are used: +0.7 of the
//!   wind's pressure on the front, −0.9 behind the front edge falling to −0.4, −0.6 on the sides, −0.25 at the back. The eddies go down the box at six tenths of the wind's speed and are what makes the sheet
//!   ripple and snatch at its ropes (a fifth of the wind's speed over the box's height of them a second, Strouhal's; their size is an **estimate**).
//! - **Off the load,** a part of the sheet that has come loose is a flag: the wind takes it by the face it shows, against its own motion.
//! - **The ropes** pull at eyelets in its hem. An eyelet pulls out at some 900 N of a new sheet (an **estimate**), and leaves a cut: from there a third of that tears the cloth on. So one lost eyelet hands its load
//!   to its neighbours, and the sheet goes from one end to the other.

use core::f64::consts::TAU;

use kn_math::{DVec3, det};

use crate::fabric::{Cell, Cloth, Sheet};

const G: DVec3 = DVec3::new(0.0, -9.806_65, 0.0);
const AIR: f64 = 1.25;
/// The load's half length and half width, its height at its sides and how much higher its middle is, m.
pub const LOAD: (f64, f64, f64, f64) = (2.0, 1.0, 1.5, 0.06);
/// The sheet's cells, m, and how many corners it has along and across: 0.4 m hang over on every side.
const CELL: f64 = 0.2;
const CORNERS: [usize; 2] = [25, 15];
/// How far apart the ropes are, cells; how far under the load's top edge they are tied, m; what they give, N/m; and what they are tied with, N.
const EACH: usize = 2;
const TIED: f64 = 1.1;
const ROPE: f64 = 12e3;
const TAUT: f64 = 60.0;
/// What pulls an eyelet out of a new sheet's hem, N.
const EYELET: f64 = 900.0;
/// How the cloth slides on the load.
const SLIDES: f64 = 0.35;
/// How far off the load the wind takes it for a flag and not a skin, m, and how hard the wind is on its face then.
const FREE: f64 = 0.4;
const FLAG: f64 = 1.1;
/// The eddies: how strong they are beside the wind's pressure, how fast they go down the load beside the wind, and how often they come, by the load's height.
const EDDIES: (f64, f64, f64) = (0.35, 0.6, 0.2);
/// The steps it settles for as it is tied down.
const SETTLES: u32 = 480;
/// How far it has to be blown before it is gone, m.
const GONE: f64 = 25.0;

/// A rope to one of its eyelets.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tie {
    /// The corner its eyelet is at, and where its other end is made fast.
    pub corner: usize,
    /// See [`Tie::corner`].
    pub hook: DVec3,
    /// Its length without a pull on it.
    long: f64,
    /// Its pull over the last step, N.
    pub pull: f64,
    /// Whether it still holds.
    pub holds: bool,
}

/// The sheet over its load.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tarp {
    /// The cloth.
    pub sheet: Sheet,
    /// Its ropes.
    pub ties: Vec<Tie>,
    eyelet: f64,
    time: f64,
    pushes: Vec<DVec3>,
}

/// The load's top over `z` across it.
fn top(z: f64) -> f64 {
    let across = z / LOAD.1;
    LOAD.2 + LOAD.3 * (1.0 - across * across).max(0.0)
}

/// The place on the load nearest to `p`, for one outside it.
fn nearest(p: DVec3) -> DVec3 {
    let z = p.z.clamp(-LOAD.1, LOAD.1);
    DVec3::new(p.x.clamp(-LOAD.0, LOAD.0), p.y.clamp(0.0, top(z)), z)
}

/// `at`, which was at `was`, kept out of the load.
fn keep_out(at: &mut DVec3, was: DVec3) {
    let [ends, sides, over] = [LOAD.0 - at.x.abs(), LOAD.1 - at.z.abs(), top(at.z) - at.y];
    if ends <= 0.0 || sides <= 0.0 || over <= 0.0 || at.y < 0.0 {
        return;
    }
    let (out, deep) = if over <= ends && over <= sides {
        (DVec3::Y, over)
    } else if sides <= ends {
        (DVec3::Z * 1.0_f64.copysign(at.z), sides)
    } else {
        (DVec3::X * 1.0_f64.copysign(at.x), ends)
    };
    *at += deep * out;
    let slid = *at - was;
    let slid = slid - slid.dot(out) * out;
    let far = slid.length();
    if far > 1e-12 {
        *at -= slid * (SLIDES * deep / far).min(1.0);
    }
}

impl Tarp {
    /// A sheet of `cloth` tied down over the load, with every rope where `ties` says so for its number round the hem.
    #[must_use]
    pub fn new(cloth: &Cloth, ties: impl Fn(usize) -> bool) -> Self {
        let [n, m] = CORNERS;
        let middle = |last: usize| 0.5 * real(last - 1);
        // How far along or across a corner lies, and how much of that hangs down past the load's edge.
        let folds = |i: usize, last: usize, half: f64| {
            let from = CELL * (real(i) - middle(last));
            let hangs = (from.abs() - half).max(0.0);
            (from.clamp(-half, half) + (0.01 * f64::from(u8::from(hangs > 0.0))).copysign(from), hangs)
        };
        let lies = |i: usize, j: usize| {
            let ((x, over_x), (z, over_z)) = (folds(i, n, LOAD.0), folds(j, m, LOAD.1));
            DVec3::new(x, top(z) + 0.002 - over_x - over_z, z)
        };
        let sheet = Sheet::new(cloth, CELL, CORNERS, lies);
        let mut hem: Vec<(usize, usize)> = (0..n).step_by(EACH).flat_map(|i| [(i, 0), (i, m - 1)]).collect();
        hem.extend((EACH..m - 1).step_by(EACH).flat_map(|j| [(0, j), (n - 1, j)]));
        let ties = hem.into_iter().enumerate().filter(|(k, _)| ties(*k)).filter_map(|(_, (i, j))| {
            let at = lies(i, j);
            let hook = DVec3::new(at.x, LOAD.2 - TIED, at.z);
            let long = (at - hook).length() - TAUT / ROPE;
            Some(Tie { corner: sheet.corner(i, j)?, hook, long, pull: 0.0, holds: true })
        });
        let ties = ties.collect();
        let pushes = vec![DVec3::ZERO; n * m];
        let eyelet = EYELET * cloth.bears / Cloth::LORRY.bears;
        let mut tarp = Self { sheet, ties, eyelet: f64::INFINITY, time: 0.0, pushes };
        // It is drawn tight as it is tied: nothing gives while it settles.
        tarp.sheet.spare(true);
        (0..SETTLES).for_each(|_| tarp.step(0.0, 1.0 / 240.0));
        tarp.sheet.spare(false);
        Self { eyelet, time: 0.0, ..tarp }
    }

    /// How many of its ropes still hold.
    #[must_use]
    pub fn held(&self) -> usize {
        self.ties.iter().filter(|t| t.holds).count()
    }

    /// The hardest pull on any of its ropes over the last step, N.
    #[must_use]
    pub fn hardest(&self) -> f64 {
        self.ties.iter().filter(|t| t.holds).map(|t| t.pull).fold(0.0, f64::max)
    }

    /// Whether it has been blown away.
    #[must_use]
    pub fn gone(&self) -> bool {
        self.held() == 0 && self.sheet.at().iter().all(|p| p.x > GONE)
    }

    /// Cuts the rope `k` round its hem, or unties it.
    pub fn untie(&mut self, k: usize) {
        if let Some(t) = self.ties.get_mut(k) {
            t.holds = false;
        }
    }

    /// The wind's push on `cell` in a wind of `speed` along the load, N.
    fn blown(&self, cell: &Cell, speed: f64) -> DVec3 {
        let size = cell.face.length();
        if size <= 0.0 {
            return DVec3::ZERO;
        }
        let on = nearest(cell.middle);
        let off = cell.middle - on;
        let far = off.length();
        // The face of the load it lies on, and what the wind's pressure is there.
        let q = 0.5 * AIR * speed * speed;
        let (out, share) = if on.y >= top(on.z) - 1e-9 && off.y >= off.x.abs().max(off.z.abs()) {
            let along = ((on.x + LOAD.0) / LOAD.0).min(1.0);
            (DVec3::Y, -0.9 + 0.5 * along)
        } else if off.x.abs() >= off.z.abs() {
            (DVec3::X.copysign(off), if off.x < 0.0 { 0.7 } else { -0.25 })
        } else {
            (DVec3::Z.copysign(off), -0.6)
        };
        let face = if cell.face.dot(out) < 0.0 { -cell.face } else { cell.face };
        let n = face / size;
        let (strong, goes, often) = EDDIES;
        let beats = TAU * often * speed / LOAD.2 * (self.time - (on.x + LOAD.0) / (goes * speed.max(0.1)));
        // Two trains of them, not quite in step across the load.
        let eddy = strong * (0.6 * det::sin(beats) + 0.4 * det::sin(1.7 * beats + 1.3 * on.z));
        let skin = -q * (share + eddy) - 0.5 * AIR * (speed + cell.moves.length()) * cell.moves.dot(n);
        let blows = DVec3::X * speed - cell.moves;
        let flag = 0.5 * AIR * FLAG * blows.length() * blows.dot(n);
        let free = (far / FREE).min(1.0);
        (skin * (1.0 - free) + flag * free) * face
    }

    /// `dt` s on in a wind of `speed`, m/s, along the load, some milliseconds.
    pub fn step(&mut self, speed: f64, dt: f64) {
        self.time += dt;
        let mut pushes = core::mem::take(&mut self.pushes);
        pushes.iter_mut().for_each(|p| *p = DVec3::ZERO);
        for cell in self.sheet.cells() {
            let push = 0.25 * self.blown(&cell, speed);
            for k in cell.corners {
                if let Some(p) = pushes.get_mut(k) {
                    *p += push;
                }
            }
        }
        // Where along the hem a corner is tied, by its number.
        let mut ropes: Vec<Option<(DVec3, f64, f64)>> = vec![None; pushes.len()];
        for t in self.ties.iter().filter(|t| t.holds) {
            if let Some(r) = ropes.get_mut(t.corner) {
                *r = Some((t.hook, t.long, 0.0));
            }
        }
        let rounds = (dt / crate::fabric::FINE).round().max(1.0);
        let h = dt / rounds;
        self.sheet.step(dt, G, &pushes, |k, at, was, light| {
            if let Some(Some((hook, long, pull))) = ropes.get_mut(k) {
                let way = *at - *hook;
                let over = way.length() - *long;
                if over > 0.0 {
                    let meets = over / (light + 1.0 / (ROPE * h * h));
                    *pull += meets / (h * h * rounds);
                    *at -= light * meets * way.normalize_or_zero();
                }
            }
            keep_out(at, was);
            at.y = at.y.max(0.0);
        });
        for t in &mut self.ties {
            t.pull = ropes.get(t.corner).copied().flatten().map_or(0.0, |(.., pull)| pull);
            if t.holds && t.pull > self.eyelet {
                t.holds = false;
                self.sheet.cuts(t.corner);
            }
        }
        self.pushes = pushes;
    }
}

fn real(k: usize) -> f64 {
    u32::try_from(k).map_or(0.0, f64::from)
}

#[cfg(test)]
mod tests;
