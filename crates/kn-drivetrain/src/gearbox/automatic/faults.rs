//! An automatic's valves and what its controller makes of them.
//!
//! Each pack has its own solenoid ([`Solenoid`]) and a pressure switch behind it, as many real boxes have. The controller watches the switches: a pack that
//! has no pressure when it should, or has it when it should not, for [`KNOWS`] is known to have failed. From then on it keeps to the gears that pack does not
//! spoil (limp home): those without a dead pack, or those that need one that will not let go. A leak that leaves more than half the pressure is never known: the
//! switch closes all the same, and the pack slips and burns.

use super::{Automatic, PACKS, Ratio};
use crate::gearbox::Solenoid;

/// How long a switch must disagree before the controller believes it, s.
const KNOWS: f64 = 0.5;
/// The pressure at which a switch closes, a share of what the pump has.
const SWITCH: f64 = 0.25;

/// The state of the packs' valves.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct Faults {
    valves: [Solenoid; PACKS],
    /// How long each switch has disagreed, s, and which packs are known to have failed, on or off.
    wrong: [f64; PACKS],
    known: [Option<bool>; PACKS],
}

impl Faults {
    /// What pack `pack` gets of the pressure `asked` for it, and what its switch tells over `dt`.
    pub(super) fn gives(&mut self, pack: usize, asked: f64, most: f64, dt: f64) -> f64 {
        let got = self.valves.get(pack).map_or(asked, |v| v.gives(asked, most));
        let (on, wants) = (got > SWITCH * most, asked > SWITCH * most);
        if let (Some(wrong), Some(known)) = (self.wrong.get_mut(pack), self.known.get_mut(pack)) {
            *wrong = if on == wants { 0.0 } else { *wrong + dt };
            if *wrong > KNOWS {
                *known = Some(on);
            }
        }
        got
    }

    /// Whether `gear` can be had with the packs known to have failed.
    fn has(&self, gear: Ratio) -> bool {
        let shut = gear.packs().unwrap_or_default();
        self.known.iter().enumerate().all(|(p, k)| k.is_none_or(|on| on == shut.contains(&p)))
    }

    /// The forward gear nearest `gear` that can be had, the higher of two; none if there is none.
    pub(super) fn nearest(&self, gear: Ratio) -> Ratio {
        let Ratio::Forward(g) = gear else { return gear };
        (0..6)
            .filter(|k| self.has(Ratio::Forward(*k)))
            .rev()
            .min_by_key(|k| k.abs_diff(g))
            .map_or(Ratio::Neutral, Ratio::Forward)
    }
}

impl Automatic {
    /// Fits pack `pack` (A to E, 0 to 4) with a valve in this state, and has its controller forget what it knew.
    pub fn set_valve(&mut self, pack: usize, valve: Solenoid) {
        if let Some(v) = self.faults.valves.get_mut(pack) {
            *v = valve;
        }
        (self.faults.wrong, self.faults.known) = ([0.0; PACKS], [None; PACKS]);
    }

    /// How a pack's valve is.
    #[must_use]
    pub fn valve(&self, pack: usize) -> Solenoid {
        self.faults.valves.get(pack).copied().unwrap_or_default()
    }

    /// Whether its controller knows of a failed pack and keeps to the gears it has left.
    #[must_use]
    pub fn limps(&self) -> bool {
        self.faults.known.iter().any(Option::is_some)
    }
}
