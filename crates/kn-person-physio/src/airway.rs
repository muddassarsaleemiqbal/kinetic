//! Holding one's breath under water, and drowning (`person.md` §9.3: the airway under water; `docs/decisions.md` §961).
//!
//! What counts is the oxygen used since the last breath, so hard work shortens it: a litre burned gives 20.9 kJ, and a resting
//! body of 100 W uses 0.29 L a minute, a hard swimmer of 600 W six times that.
//!
//! - **The breath breaks** once [`HELD`] is used: 73 s at rest, 12 s swimming hard. Untrained people hold it 1 to 1½ min at rest and
//!   some 15 s at hard work; it is the carbon dioxide that makes them breathe, long before the oxygen is gone.
//! - **They breathe water** from then on, and pass out once [`OUT`] is used: some 2 min after the breath broke at rest, 20 s after at hard work. One who is
//!   already out holds no breath: water goes in at once. It fills the lungs within [`FILLS`] s.
//! - **The heart stops** once [`GONE`] is used, some 3 min more, for an unconscious body uses little.
//! - **Air again** gives it all back in a few breaths ([`BREATHS`]), slower for one who has breathed water ([`COUGHS`]). One who had only passed out comes
//!   round by themselves.
//!
//! The times are as first-aid and diving texts give them, recalled and not looked up (issue #113); the litres are set to meet them.

use kn_math::det;
use kn_units::{Seconds, Watts};

/// The oxygen used since the last breath at which the breath breaks, at which a person passes out, and at which the heart
/// stops, L.
const HELD: f64 = 0.35;
const OUT: f64 = 0.90;
const GONE: f64 = 1.75;
/// How soon air gives it back, s, and to one who has breathed water, s.
const BREATHS: f64 = 6.0;
const COUGHS: f64 = 25.0;
/// How long it takes breathed water to fill the lungs, s (estimate).
const FILLS: f64 = 60.0;
/// The heat a litre of oxygen gives when it is burned, J.
const OXYGEN: f64 = 20.9e3;
/// The oxygen a person breathing freely can draw, L/s: three litres a minute, an untrained adult's own most.
const MOST: f64 = 0.05;

/// A person's airway, stepped with whether it is under water.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Airway {
    used: f64,
    water: bool,
    filled: f64,
    out: bool,
    stopped: bool,
    /// The share of a breath a load on the chest takes from them, 0 where nothing presses on it ([`crate::crush`]).
    squeezed: f64,
}

impl Airway {
    /// What a load on the chest leaves them of a breath, 1 a whole one and 0 none: [`crate::crush::breathes`] of the
    /// load pressing on it. It holds until it is set again, and a person who is not pinned draws a whole breath.
    pub fn crushed(&mut self, share: f64) {
        self.squeezed = 1.0 - share.clamp(0.0, 1.0);
    }

    /// How much of a breath a load on their chest leaves them, 1 a whole one.
    #[must_use]
    pub fn breath(&self) -> f64 {
        1.0 - self.squeezed
    }

    /// A step of `dt` with the mouth `under` water or not, `awake` or out, at a metabolic rate of `work`. A chest
    /// under a load ([`Self::crushed`]) runs the same want of air as one under water, in the share of it the load
    /// takes: pinned hard enough, they pass out and the heart stops as a drowning one's would.
    pub fn step(&mut self, (under, awake): (bool, bool), work: Watts, dt: Seconds) {
        let h = det::max(dt.value(), 0.0);
        if !under && self.squeezed > 0.0 && !self.stopped {
            // What the chest can draw against the load, against what the body is burning.
            let draws = (1.0 - self.squeezed) * MOST;
            let burns = det::max(work.value(), 0.0) / OXYGEN;
            if burns > draws {
                self.used += (burns - draws) * h;
                self.out |= self.used >= OUT;
                self.stopped |= self.used >= GONE;
            } else {
                let eases = det::exp(-h * (draws - burns) / (draws * if self.water { COUGHS } else { BREATHS }));
                (self.used, self.filled) = (self.used * eases, self.filled * eases);
                if self.used < 0.5 * HELD {
                    self.out = false;
                    self.water = self.filled > 0.1;
                }
            }
            return;
        }
        if under {
            self.used += det::max(work.value(), 0.0) * h / OXYGEN;
            self.water |= self.used >= HELD || !awake;
            self.out |= self.used >= OUT;
            self.stopped |= self.used >= GONE;
            self.filled = det::min(self.filled + if self.water { h / FILLS } else { 0.0 }, 1.0);
        } else if !self.stopped {
            let left = det::exp(-h / if self.water { COUGHS } else { BREATHS });
            (self.used, self.filled) = (self.used * left, self.filled * left);
            if self.used < 0.5 * HELD {
                self.out = false;
                self.water = self.filled > 0.1;
            }
        }
    }

    /// How much of the breath they hold is gone, 1 when it breaks.
    #[must_use]
    pub fn spent(&self) -> f64 {
        self.used / HELD
    }

    /// How far water has filled the lungs, 1 when they hold no air.
    #[must_use]
    pub const fn flooded(&self) -> f64 {
        self.filled
    }

    /// Whether they have breathed water, and not yet coughed it up.
    #[must_use]
    pub const fn chokes(&self) -> bool {
        self.water
    }

    /// Whether they have passed out for want of air.
    #[must_use]
    pub const fn out(&self) -> bool {
        self.out
    }

    /// Whether the heart has stopped. It does not come back by itself.
    #[must_use]
    pub const fn stopped(&self) -> bool {
        self.stopped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Steps an airway under water at `work` until `done`, and gives how long that took, s.
    fn until(airway: &mut Airway, work: f64, done: impl Fn(&Airway) -> bool) -> f64 {
        let mut t = 0.0;
        while !done(airway) && t < 1000.0 {
            airway.step((true, true), Watts::new(work), Seconds::new(0.1));
            t += 0.1;
        }
        t
    }

    /// A chest pinned under a load runs the same want of air as one under water, in the share the load takes: a
    /// person under 2,000 N breathes with the diaphragm alone and lasts minutes, one under a flail load passes out
    /// as fast as a drowning one, and the load taken off, they come round.
    #[test]
    fn a_pinned_chest_runs_out_of_air_in_the_share_the_load_takes() {
        let pinned = |load: f64, work: f64| {
            let mut airway = Airway::default();
            airway.crushed(crate::crush::breathes(kn_units::Newtons::new(load)));
            let mut t = 0.0;
            while !airway.out() && t < 2_000.0 {
                airway.step((false, true), Watts::new(work), Seconds::new(0.1));
                t += 0.1;
            }
            (t, airway)
        };
        // Borne: 1,000 N takes nothing from the breath, so they lie there.
        assert!(pinned(1_000.0, 150.0).0 >= 2_000.0, "under 1,000 N they went out");
        // The diaphragm alone carries a man lying still, as Spiggot's 204 kg case did, but not one who struggles.
        assert!(pinned(2_000.0, 150.0).0 >= 2_000.0, "under 2,000 N, lying still, they went out");
        let fighting = pinned(2_000.0, 600.0).0;
        assert!((60.0..900.0).contains(&fighting), "under 2,000 N, struggling, they went out after {fighting:.0} s");
        // A flail load leaves no breath at all: out in a couple of minutes, as a drowning one would be.
        let (all, mut airway) = pinned(2_600.0, 150.0);
        assert!((60.0..200.0).contains(&all), "under 2,600 N they went out after {all:.0} s");
        // The load off, they come round.
        airway.crushed(1.0);
        for _ in 0..600 {
            airway.step((false, false), Watts::new(100.0), Seconds::new(0.1));
        }
        assert!(!airway.out() && !airway.stopped(), "they did not come round with the load off");
    }

    /// A breath lasts over a minute at rest and some 12 s at hard work; then they pass out, and in minutes the heart stops.
    #[test]
    fn a_breath_lasts_and_then_they_drown() {
        for (work, breath, faint) in [(100.0, 73.0, 188.0), (600.0, 12.2, 31.4)] {
            let mut a = Airway::default();
            let broke = until(&mut a, work, Airway::chokes);
            let out = broke + until(&mut a, work, Airway::out);
            assert!((broke - breath).abs() < 1.0 && (out - faint).abs() < 1.0, "{work} W: {broke} s, {out} s");
            let gone = until(&mut a, 90.0, Airway::stopped);
            assert!((150.0..240.0).contains(&gone), "{gone}");
        }
    }

    /// Air in time brings one round who has passed out, in a minute or so; not one whose heart has stopped.
    #[test]
    fn air_brings_them_round() {
        let mut a = Airway::default();
        until(&mut a, 300.0, Airway::out);
        let mut t = 0.0;
        while a.out() && t < 200.0 {
            a.step((false, true), Watts::new(90.0), Seconds::new(0.1));
            t += 0.1;
        }
        assert!((20.0..90.0).contains(&t) && a.chokes(), "{t}");
        until(&mut a, 90.0, Airway::stopped);
        for _ in 0..3000 {
            a.step((false, true), Watts::new(90.0), Seconds::new(0.1));
        }
        assert!(a.stopped() && a.out());
        // One already out holds no breath.
        let mut a = Airway::default();
        a.step((true, false), Watts::new(90.0), Seconds::new(1.0));
        assert!(a.chokes() && a.flooded() > 0.0 && !a.out());
    }
}
