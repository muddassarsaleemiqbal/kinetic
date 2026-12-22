//! The foreman: a round of the cranes and the sets on foot, a gauge put on one machine after another.
//!
//! Where he is and what his gauge is on follow from the step alone, so the patrol has nothing to save.

use kn_math::DVec3;

use super::YardSize;
use crate::terrain::mud::Lane;
use crate::{DT_COUPLED, time_of};

/// His round, m: down one side of the first site's cranes and back up the other, at a walk, m/s.
const ROUND: Lane = Lane { z: 410.0, ends: [40.0, 430.0], radius: 45.0 };
const WALK: f64 = 1.4;
/// His first gauge goes on at 12 s, the next every 20 s, each for 10 s: steps.
const FIRST: u64 = 12 * 240;
const VISIT: u64 = 20 * 240;
const READS: u64 = 10 * 240;
/// Which machine each visit is to: this many on from the last, prime to the counts the sites have.
const SKIP: u64 = 7;

/// A machine with a gauge on it, by its number among its kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Gauged {
    /// A crane, its lift cylinder's pressure read.
    Crane(u32),
    /// A genset, its bus's frequency read.
    Set(u32),
}

impl Gauged {
    /// The machine's number on a site of `size`.
    pub(super) fn machine(self, size: YardSize) -> u32 {
        match self {
            Self::Crane(k) => k,
            Self::Set(k) => size.machines() - size.sets + k,
        }
    }
}

/// The foreman on his round.
pub(super) struct Patrol {
    size: YardSize,
    step: u64,
}

impl Patrol {
    /// A round of a site of `size`.
    pub(super) const fn new(size: YardSize) -> Self {
        Self { size, step: 0 }
    }

    /// Moves him on to step `step`; where he is, m.
    pub(super) fn walk(&mut self, step: u64) -> DVec3 {
        self.step = step;
        self.at()
    }

    /// Where he is now, m.
    pub(super) fn at(&self) -> DVec3 {
        let (x, z, _, _) = ROUND.at(WALK * time_of(self.step, DT_COUPLED));
        DVec3::new(x, 1.0, z)
    }

    /// What his gauge is on now, if anything.
    pub(super) fn on(&self) -> Option<Gauged> {
        let since = self.step.checked_sub(FIRST)?;
        let count = u64::from(self.size.cranes + self.size.sets);
        if since % VISIT >= READS || count == 0 {
            return None;
        }
        let k = u32::try_from((since / VISIT * SKIP) % count).ok()?;
        Some(if k < self.size.cranes { Gauged::Crane(k) } else { Gauged::Set(k - self.size.cranes) })
    }

    /// The number on the site of the machine his gauge is on.
    pub(super) fn gauge(&self) -> Option<u32> {
        self.on().map(|g| g.machine(self.size))
    }

    /// The gauges he has put on so far.
    pub(super) fn attached(&self) -> u32 {
        self.step.checked_sub(FIRST).map_or(0, |s| u32::try_from(s / VISIT + 1).unwrap_or(u32::MAX))
    }
}
