//! W′ balance: the reserve drains above critical power and refills below it.

use kn_math::det;
use kn_units::{Joules, Kelvin, Seconds, Watts};

use crate::metabolic::MUSCLE_EFFICIENCY;

/// Heat's largest cut of critical power, at WBGT 32 °C and above (`person-physiology-camera.md` §1.2).
const HEAT_CUT: f64 = 0.15;
/// The WBGT where heat starts to cut critical power, °C: ISO 7243's reference for acclimatised heavy work lies
/// near 25–28 °C (ISO 7243:2017 Annex A); the cut grows linearly from here to 32 °C (estimate, `docs/decisions.md`
/// §461).
const HEAT_FROM: f64 = 28.0;
/// The WBGT of the full cut, °C.
const HEAT_FULL: f64 = 32.0;

/// A person's aerobic and anaerobic capacity, as metabolic power and energy.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Capacity {
    /// Critical power, the highest metabolic rate sustained without drawing on the reserve.
    pub critical: Watts,
    /// The anaerobic reserve's size, W′, metabolic.
    pub reserve: Joules,
}

impl Capacity {
    /// The reference active worker: 820 W of critical power (about 70 % of a VO₂max of 42 ml/(kg·min), ACSM norms
    /// and Poole et al. 2016, from memory: to verify) and a 64 kJ reserve, about 16 kJ mechanical
    /// (`person-physiology-camera.md` §1.1; research estimates, `docs/research/prevalidate-person.md` §2.7).
    pub const REFERENCE: Self = Self { critical: Watts::new(820.0), reserve: Joules::new(64_000.0) };

    /// The capacity in heat of wet-bulb globe temperature `wbgt`: critical power cut by up to 15 %, linearly from
    /// 28 °C to 32 °C and held there.
    #[must_use]
    pub fn in_heat(self, wbgt: Kelvin) -> Self {
        let share = det::clamp((wbgt.to_celsius() - HEAT_FROM) / (HEAT_FULL - HEAT_FROM), 0.0, 1.0);
        Self { critical: self.critical * (1.0 - HEAT_CUT * share), reserve: self.reserve }
    }
}

/// The anaerobic reserve W′ still in hand.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reserve {
    remaining: Joules,
}

impl Reserve {
    /// A full reserve of `capacity`.
    #[must_use]
    pub fn full(capacity: Capacity) -> Self {
        Self { remaining: capacity.reserve }
    }

    /// The reserve left.
    #[must_use]
    pub fn remaining(self) -> Joules {
        self.remaining
    }

    /// The exertion, `1 − W′_rem / W′_max`, from 0 rested to 1 spent.
    #[must_use]
    pub fn exertion(self, capacity: Capacity) -> f64 {
        let full = capacity.reserve.value();
        if full > 0.0 { det::clamp(1.0 - self.remaining.value() / full, 0.0, 1.0) } else { 1.0 }
    }

    /// Skiba et al.'s recovery time constant at a metabolic rate `metabolic` below critical power:
    /// `τ = 546 e^(−0.01 D) + 316` s, with `D` how far below critical power the person works, in mechanical watts
    /// as Skiba measured it on the ergometer (`D = 0.25 (CP − M)`, §461). Resting (seated, or standing idle) it is
    /// scaled into 25–45 s, `τ = 25 + 20 e^(−0.01 D)`, so waiting never feels tedious: the design's deliberate
    /// departure, accepted in `docs/fidelity.md` (C17).
    #[must_use]
    pub fn recovery_time(capacity: Capacity, metabolic: Watts, resting: bool) -> Seconds {
        let below = MUSCLE_EFFICIENCY * (capacity.critical - metabolic).value().max(0.0);
        let fall = det::exp(-0.01 * below);
        Seconds::new(if resting { 25.0 + 20.0 * fall } else { 546.0 * fall + 316.0 })
    }

    /// Advances the reserve over `dt` at a steady metabolic rate `metabolic`: drained at `M − CP` above critical
    /// power, `dW′/dt = −(M − CP)`, down to empty; refilled below it by the exact solution of
    /// `dW′/dt = (W′_max − W′) / τ`, so the step size changes nothing but the rounding.
    pub fn step(&mut self, capacity: Capacity, metabolic: Watts, resting: bool, dt: Seconds) {
        let h = dt.value().max(0.0);
        let full = capacity.reserve.value();
        let over = (metabolic - capacity.critical).value();
        let now = self.remaining.value();
        let next = if over > 0.0 {
            now - over * h
        } else {
            let tau = Self::recovery_time(capacity, metabolic, resting).value();
            full - (full - now) * det::exp(-h / tau)
        };
        self.remaining = Joules::new(det::clamp(next, 0.0, full));
    }

    /// The reserve refilled, as after a long rest or a time skip.
    pub fn refill(&mut self, capacity: Capacity) {
        self.remaining = capacity.reserve;
    }
}
