//! A hot-spot's fatigue count across the tiers (`lod-systems.md` §2.3, LOD-15). At full detail every frame's stress is
//! counted; at the reduced and lumped tiers the reduced model's own member stress is counted when it has one, and the
//! count is frozen when it has none, which under-counts and says so (quasi-static stress gives 6–11 × less damage than
//! dynamic on a road-excited frame); at the statistical tier and asleep it is frozen. The step a tier changes on is
//! never counted, since its load is the jump between two models (a single `J/h` spike can add Miner damage of 0.1), and
//! the rainflow stack is kept across every change, so counting resumes on promotion without losing or doubling a cycle.

use kn_fatigue::HotSpot;
use kn_lod_core::SimLod;
use kn_units::Pascals;

/// A hot-spot counted across the tiers.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TieredSpot {
    spot: HotSpot,
    tier: SimLod,
    /// Whether the next sample is the step a tier changed on.
    changed: bool,
}

impl TieredSpot {
    /// `spot`, counted at full detail.
    #[must_use]
    pub const fn new(spot: HotSpot) -> Self {
        Self { spot, tier: SimLod::Full, changed: false }
    }

    /// Moves it to `tier`; the next sample is the changing step's and is not counted.
    pub fn set_tier(&mut self, tier: SimLod) {
        if tier != self.tier {
            self.tier = tier;
            self.changed = true;
        }
    }

    /// Takes this step's stress from its tier's model, `None` where the model has no member stress (frozen).
    pub fn sample(&mut self, stress: Option<Pascals>) {
        if core::mem::take(&mut self.changed) {
            return;
        }
        let counted = matches!(self.tier, SimLod::Full | SimLod::Reduced | SimLod::Lumped);
        if let (true, Some(s)) = (counted, stress) {
            self.spot.sample(s);
        }
    }

    /// Its hot-spot, with its Miner sum.
    #[must_use]
    pub const fn spot(&self) -> &HotSpot {
        &self.spot
    }

    /// Its tier.
    #[must_use]
    pub const fn tier(&self) -> SimLod {
        self.tier
    }
}

#[cfg(test)]
mod tests {
    use kn_fatigue::{Detail, HotSpot};
    use kn_lod_core::SimLod;
    use kn_units::Pascals;

    use super::TieredSpot;

    /// One cycle of a crane boom's root: 40 MPa dead load, ±60 MPa, sampled 24 times.
    fn cycle(k: u32) -> Pascals {
        Pascals::new(40e6 + 60e6 * libm::sin(core::f64::consts::TAU * f64::from(k % 24) / 24.0))
    }

    /// LOD-15: a welded category-71 boom root cycled 500 times at LOD0 (range 120 MPa), demoted to LOD2 and held at its
    /// 40 MPa dead load for ten minutes at 30 Hz, the demotion's and promotion's steps each a 300 MPa jump between
    /// models, then promoted for 500 more. Its Miner sum (the open residue as half cycles) is the uninterrupted
    /// thousand cycles' to 1e-12 (the idle adds none and neither jump is counted); counted, the two jumps would have
    /// added 9 %, mostly their own 600 MPa half cycle (`2·10⁶ (71/600)³` = 3,314 cycles to failure).
    #[test]
    fn a_booms_fatigue_carries_across_the_tiers() {
        let detail = Detail::welded(Pascals::new(71e6));
        let mut twin = HotSpot::new(detail);
        for k in 0..1_000 * 24 {
            twin.sample(cycle(k));
        }
        let mut spot = TieredSpot::new(HotSpot::new(detail));
        let mut naive = HotSpot::new(detail);
        let both = |s: &mut TieredSpot, n: &mut HotSpot, x: Pascals| {
            s.sample(Some(x));
            n.sample(x);
        };
        for k in 0..500 * 24 {
            both(&mut spot, &mut naive, cycle(k));
        }
        spot.set_tier(SimLod::Lumped);
        both(&mut spot, &mut naive, Pascals::new(340e6));
        for _ in 0..600 * 30 {
            both(&mut spot, &mut naive, Pascals::new(40e6));
        }
        spot.set_tier(SimLod::Full);
        both(&mut spot, &mut naive, Pascals::new(-260e6));
        for k in 500 * 24..1_000 * 24 {
            both(&mut spot, &mut naive, cycle(k));
        }
        // As at the end of a history: the open residue counted as half cycles.
        let (got, want, jumps) =
            (spot.spot().damage_with_residue(), twin.damage_with_residue(), naive.damage_with_residue());
        println!("Miner {got:.6e}, uninterrupted {want:.6e}, counting the jumps {jumps:.6e}");
        assert!((got - want).abs() <= 1e-12 * want && want > 0.0, "{got} against {want}");
        assert!(jumps - want > 0.05 * want, "the jumps would have counted {}", jumps - want);
    }
}
