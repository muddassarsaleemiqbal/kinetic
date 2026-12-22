//! The truck's driver: feet on the pedals and a hand on the lever, by the clock (**estimates** of an ordinary driver's
//! times).

use kn_drivetrain::clutch::Cover;
use kn_drivetrain::gearbox::{Synchro, SynchroBox};
use kn_units::{Meters, Newtons};

/// The pedal's floor is this far past the bite point.
const FLOOR: f64 = 1.5;
/// The pedal's full stroke down, and up outside the bite, s.
const DOWN: f64 = 0.15;
const UP: f64 = 0.4;
/// The way up through the bite, s.
const BITE: f64 = 1.6;
/// The hand's push on the lever at the fork, N.
const FORK: f64 = 1500.0;
/// Riding the clutch, the share of the pedal-up clamp the driver keeps.
const HALF: f64 = 0.5;

/// A gear change under way.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Change {
    /// The gear asked for, or neutral.
    to: Option<usize>,
    /// Whether it is rammed in past its ring.
    rammed: bool,
    /// Whether the lever has left the last gear.
    out: bool,
}

/// The driver.
#[derive(Clone, Copy, Debug)]
pub(super) struct Driver {
    /// The accelerator the driver wants when not changing gear, 0 to 1.
    pub(super) foot: f64,
    /// The gear last asked for.
    pub(super) asked: Option<usize>,
    change: Option<Change>,
    riding: bool,
    /// The release bearing's travel, m, and its travel at the floor and the bite.
    travel: f64,
    floor: f64,
    bite: f64,
}

impl Driver {
    pub(super) const fn new() -> Self {
        Self { foot: 0.0, asked: None, change: None, riding: false, travel: 0.0, floor: 1.0, bite: 0.5 }
    }

    /// Starts a change to `to`.
    pub(super) const fn change(&mut self, to: Option<usize>, rammed: bool) {
        self.asked = to;
        self.change = Some(Change { to, rammed, out: false });
    }

    /// Rides the clutch, or stops.
    pub(super) const fn ride(&mut self) {
        self.riding = !self.riding;
    }

    pub(super) const fn riding(&self) -> bool {
        self.riding
    }

    /// The release bearing's travel, m.
    pub(super) const fn travel(&self) -> f64 {
        self.travel
    }

    /// The release bearing's travel with the pedal on the floor, m.
    pub(super) const fn floor(&self) -> f64 {
        self.floor
    }

    /// The pedal came no further than `travel` of what the foot asked.
    pub(super) const fn stopped(&mut self, travel: f64) {
        self.travel = travel;
    }

    /// The pedal, 0 up to 1 on the floor.
    pub(super) fn pedal(&self) -> f64 {
        self.travel / self.floor.max(1e-9)
    }

    /// The accelerator now: lifted while the pedal is past the bite, unless the clutch is ridden.
    pub(super) fn accelerator(&self) -> f64 {
        if self.change.is_some() && !self.riding { 0.0 } else { self.foot }
    }

    /// `dt` of driving: moves the pedal and, on the floor, the lever.
    pub(super) fn drive(&mut self, cover: &Cover, thinned: Meters, gears: &mut SynchroBox, dt: f64) {
        self.bite = cover.bite(thinned).value();
        self.floor = FLOOR * self.bite;
        if let Some(c) = self.change {
            self.travel = (self.travel + self.floor * dt / DOWN).min(self.floor);
            if self.travel >= self.floor {
                self.change = lever(c, gears);
            }
            return;
        }
        let held = if self.riding { half(cover, thinned, self.bite) } else { 0.0 };
        let slow = self.travel <= self.bite && self.travel > held;
        let rate = if slow { self.bite / BITE } else { self.floor / UP };
        let step = rate * dt;
        self.travel += (held - self.travel).clamp(-step, step);
    }
}

/// The lever's part of a change with the pedal on the floor: out of the old gear, into the new; `None` when it is in.
fn lever(mut c: Change, gears: &mut SynchroBox) -> Option<Change> {
    if !c.out {
        gears.select(None, Newtons::ZERO);
        c.out = true;
        return Some(c);
    }
    match (c.to, gears.state()) {
        (None, _) => None,
        (Some(g), Synchro::Engaged(at)) if at == g => None,
        (Some(g), _) if c.rammed => {
            gears.force(g);
            Some(c)
        }
        (Some(g), Synchro::Neutral) => {
            gears.select(Some(g), Newtons::new(FORK));
            Some(c)
        }
        _ => Some(c),
    }
}

/// The travel that leaves [`HALF`] the clamp, by halving between the pedal's top and the bite.
fn half(cover: &Cover, thinned: Meters, bite: f64) -> f64 {
    let want = HALF * cover.clamp(Meters::ZERO, thinned).value();
    let (mut top, mut low) = (0.0, bite);
    for _ in 0..30 {
        let mid = 0.5 * (top + low);
        if cover.clamp(Meters::new(mid), thinned).value() > want { top = mid } else { low = mid }
    }
    0.5 * (top + low)
}
