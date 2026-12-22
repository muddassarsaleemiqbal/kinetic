//! What wears and breaks in a brushed machine: its brushes, and its armature flung apart.
//!
//! A brush wears by the distance its commutator slides under it and by the charge that crosses it (the arc at each
//! bar), so its life is given as both, each to the end of it alone, and the shares add (Miner's sum; the split into a
//! mechanical and an electrical wear is Holm's, *Electric Contacts*, 4th ed. 1967, §§ 41–43). Its spring follows it down;
//! over the last tenth the spring reaches its stop and the brush floats, its contact going from whole to none: the
//! starter that works only when it is hit.
//!
//! An armature's bars and end turns are held by bands good to some speed. A series machine let go of its load has almost
//! no field, and so runs up past it (`machines-electric.md` §8.2): the turns fly, and the winding is open.

/// The share of its life at which a brush's spring reaches its stop.
const FLOATS: f64 = 0.9;
/// The least contact taken as one, below which the brush is off.
const LEAST: f64 = 1e-3;

/// A brushed machine's wear, and what it stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Wear {
    /// The charge, C, and the armature's turning, rad, that each alone wear the brushes out.
    pub(super) life: Option<(f64, f64)>,
    /// The share of the brushes gone.
    pub(super) worn: f64,
    /// The speed its armature flies apart at, rad/s.
    pub(super) bursts: f64,
    /// Whether the armature's winding is open: flown apart, or burnt.
    pub(super) open: bool,
}

impl Wear {
    pub(super) const NONE: Self = Self { life: None, worn: 0.0, bursts: f64::INFINITY, open: false };

    /// The brushes' contact, 1 whole to 0 off.
    pub(super) fn contact(&self) -> f64 {
        if self.open {
            return 0.0;
        }
        let left = ((1.0 - self.worn) / (1.0 - FLOATS)).clamp(0.0, 1.0);
        if left < LEAST { 0.0 } else { left }
    }

    /// Its brushes' wear from `crossed` C over `turned` rad.
    pub(super) fn wear(&mut self, crossed: f64, turned: f64) {
        if let Some((charge, turning)) = self.life {
            self.worn += crossed.abs() / charge.max(1e-9) + turned.abs() / turning.max(1e-9);
            self.worn = self.worn.min(1.0);
        }
    }

    /// A step of `dt` s carrying `current` A at `rate` rad/s.
    pub(super) fn step(&mut self, current: f64, rate: f64, dt: f64) {
        self.wear(current * dt, rate * dt);
        self.open |= rate.abs() > self.bursts;
    }
}
