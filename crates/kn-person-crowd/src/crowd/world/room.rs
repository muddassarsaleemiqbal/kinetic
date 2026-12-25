//! Nobody stands where someone else does.
//!
//! The social force alone lets them: its push is soft, a few metres a second squared at a shoulder's distance, and
//! none at all for two on one spot. People who waited at the end of the same street stood in one another there, and
//! handed over to full bodies so, their contacts threw them apart with a hundred times their weight (decisions
//! §1379). So walkers who stand nearer than their breadth are moved apart, and a body is given only to one who has
//! room for it.

use kn_math::{DVec3, det};
use rayon::prelude::*;

use super::{Crowd, RATE};
use crate::crowd::agent::Agent;
use crate::lod::Lod;

/// The nearest two people stand, middle to middle, m: the depth of the *Highway Capacity Manual*'s standing body, 0.5
/// m by 0.6 (HCM 2000, chapter 11, after Fruin, *Pedestrian Planning and Design*, 1971).
pub const BREADTH: f64 = 0.5;
/// How much nearer still counts as room, m: the moves come to it from below.
const SLACK: f64 = 0.01;
/// The fastest one is moved aside, m/s: a step to the side (an estimate).
const ASIDE: f64 = 1.0;
/// Times each tick that those near to someone are looked at.
const ROUNDS: usize = 3;
/// The least people worth a thread of their own.
const PIECE: usize = 64;

/// Whether someone at `lod` has a body of their own in the world.
pub(super) fn embodied(lod: Lod) -> bool {
    matches!(lod, Lod::Full | Lod::Reduced)
}

/// The way from `b`, person `j`, to `a`, person `i`, on the ground, and how far it is. Two on one spot part along a
/// way of their own, each to one side.
fn between((a, i): (DVec3, usize), (b, j): (DVec3, usize)) -> (DVec3, f64) {
    let r = DVec3::new(a.x - b.x, 0.0, a.z - b.z);
    let d = r.length();
    if d > 1e-6 {
        return (r / d, d);
    }
    let turn = core::f64::consts::TAU * 0.618_033_988_75 * f64::from(u32::try_from(i.min(j)).unwrap_or(0));
    let way = DVec3::new(det::cos(turn), 0.0, det::sin(turn));
    (if i < j { way } else { -way }, d)
}

impl Crowd {
    /// Moves the kinematic walkers apart who stand nearer to someone than [`BREADTH`], each half the way, or all of it
    /// from one whose body is stepped elsewhere; no faster than [`ASIDE`]. The grid holds everyone within a tick's walk
    /// of where they are.
    pub(super) fn make_room(&mut self) {
        let most = ASIDE / f64::from(RATE);
        // Who may come too near to someone in these rounds, and how far each has been moved: at first, all.
        let mut who: Vec<(usize, DVec3)> = self.live.iter().map(|i| (*i, DVec3::ZERO)).collect();
        for _ in 0..ROUNDS {
            let (agents, grid) = (&self.agents, &self.grid);
            let mut steps: Vec<Option<DVec3>> = Vec::new();
            who.par_iter()
                .with_min_len(PIECE)
                .map(|(i, so_far)| {
                    let a = agents.get(*i).filter(|a| a.lod == Lod::Kinematic)?;
                    let (mut by, mut n, mut close) = (DVec3::ZERO, 0.0, false);
                    grid.near(a.state.position, |j| {
                        let Some(b) = agents.get(j).filter(|_| j != *i) else { return };
                        let (dx, dz) =
                            (a.state.position.x - b.state.position.x, a.state.position.z - b.state.position.z);
                        let d2 = dx * dx + dz * dz;
                        close |= d2 < (BREADTH + 2.0 * most) * (BREADTH + 2.0 * most);
                        if d2 < BREADTH * BREADTH {
                            let (way, d) = between((a.state.position, *i), (b.state.position, j));
                            by += way * ((BREADTH - d) * if embodied(b.lod) { 1.0 } else { 0.5 });
                            n += 1.0;
                        }
                    });
                    let step = if n == 0.0 { DVec3::ZERO } else { by / n };
                    close.then(|| (*so_far + step).clamp_length_max(most) - *so_far)
                })
                .collect_into_vec(&mut steps);
            let mut steps = steps.into_iter();
            who.retain_mut(|(i, so_far)| {
                let Some(step) = steps.next().flatten() else { return false };
                *so_far += step;
                if let Some(a) = self.agents.get_mut(*i) {
                    a.state.position += step;
                }
                true
            });
        }
    }

    /// Whether person `i` at `at` has room for a body, or for a fuller one: no one else who has a body stands nearer
    /// than [`BREADTH`].
    pub(super) fn has_room(&self, i: usize, at: DVec3) -> bool {
        let theirs = |a: &Agent| {
            det::hypot(a.state.position.x - at.x, a.state.position.z - at.z) < BREADTH - SLACK && embodied(a.lod)
        };
        !self.agents.iter().enumerate().any(|(j, a)| j != i && theirs(a))
    }
}
