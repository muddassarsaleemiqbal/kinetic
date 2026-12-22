//! The grease adjuster, the recoil spring and the top run's sag (`tracks.md` §3.2).
//!
//! The front idler sits on a grease cylinder (extension `x_g = V / A`) in series with a preloaded recoil spring
//! (preload `F₀`, stiffness `k`, stroke `s_max`). The chain's slack beyond the taut open belt,
//! `s = L_chain − L_taut(C)`, hangs in the top run's carrier-roller spans as shallow parabolic cables
//! (Meriam & Kraige, *Engineering Mechanics: Statics*, 7th ed., 2012, §5/8): over a span `l` with sag `δ` the cable is
//! longer than its chord by `8 δ² / (3 l)` to second order, and `δ = w l² / (8 T)`, so a run of spans `l_k` holding
//! slack `s` stands at
//!
//! ```text
//! T(C) = w √(Σ l_k³ / (24 s))
//! ```
//!
//! The idler is in equilibrium when the two runs wrapped round it balance the spring:
//! `2 T(C) = F₀ + k x`, `C = C_base + x_g − x`, `x ∈ [0, s_max]`. Below the preload the spring does not move
//! (`x = 0`); past its stroke it is solid (`x = s_max`). Between, `2T(C(x)) − F₀ − k x` falls as `x` grows, and 64
//! bisection steps find its root to the last bit of a metre's stroke, deterministically.
//!
//! A rubber band's cords stretch under the same tension (`super::super::rubber`, Hooke): their slack is
//! `s = s₀ + L T / EA`, `s₀` the unstretched band's, less than nothing where it is shorter than its path, so
//! `T² (s₀ + L T / EA) = w² Σ l_k³ / 24`. Its left side grows with `T` past `T₀ = max(0, −s₀ EA / L)`, and has passed the
//! right by `T₀ + ∛(EA / L · w² Σ l_k³ / 24)`; bisection between them finds it.
//!
//! The model is the analytic belt's (`tracks.md` §2); at full detail the same tension and sag emerge from the links
//! hanging between the idler and the sprocket, and these closed forms check them (TR-04).

use kn_units::{CubicMeters, Meters, Newtons, NewtonsPerMeter, SquareMeters};

use super::gear::open_belt_length;
use crate::rubber::Cords;

/// The recoil spring behind the grease cylinder.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Recoil {
    /// Its preload `F₀`.
    pub preload: Newtons,
    /// Its stiffness `k`.
    pub stiffness: NewtonsPerMeter,
    /// Its stroke `s_max` before it is solid.
    pub stroke: Meters,
}

/// One side's running gear, as far as its tension goes: a rear sprocket and a front idler.
#[derive(Clone, Debug, PartialEq)]
pub struct Undercarriage {
    /// The chain's loop length `N p` (worn).
    pub chain: Meters,
    /// The sprocket's pitch radius.
    pub sprocket: Meters,
    /// The idler's pitch radius.
    pub idler: Meters,
    /// The centre distance with the cylinder empty and the spring at its preload.
    pub centres: Meters,
    /// The chain's weight a metre, `w`.
    pub weight: NewtonsPerMeter,
    /// The top run's spans between the sprocket, the carrier rollers and the idler.
    pub spans: Vec<Meters>,
    /// The grease cylinder's bore area `A`.
    pub cylinder: SquareMeters,
    /// The recoil spring.
    pub recoil: Recoil,
    /// A rubber band's cords, which stretch; `None` for a steel chain, which does not.
    pub cords: Option<Cords>,
}

/// Where the idler settles for a fill of grease.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Settled {
    /// The cylinder's extension `x_g`.
    pub grease: Meters,
    /// The spring's compression past its preload, `x`.
    pub recoil: Meters,
    /// The centre distance `C`.
    pub centres: Meters,
    /// The chain's slack beyond the taut belt.
    pub slack: Meters,
    /// The static tension `T`.
    pub tension: Newtons,
}

/// The tension holding slack `slack` in spans `spans` of a chain weighing `weight` a metre: `w √(Σ l³ / (24 s))`.
/// Infinite for no slack.
#[must_use]
pub fn catenary_tension(weight: NewtonsPerMeter, spans: &[Meters], slack: Meters) -> Newtons {
    let cubes: f64 = spans.iter().map(|l| libm::pow(l.value(), 3.0)).sum();
    if slack.value().is_nan() || slack.value() <= 0.0 {
        return Newtons::new(f64::INFINITY);
    }
    Newtons::new(weight.value() * libm::sqrt(cubes / (24.0 * slack.value())))
}

/// A span's sag `w l² / (8 T)` (zero under no weight, the span's length under no tension).
#[must_use]
pub fn sag(weight: NewtonsPerMeter, span: Meters, tension: Newtons) -> Meters {
    let t = tension.value();
    if t.is_nan() || t <= 0.0 {
        return if weight.value() > 0.0 { span } else { Meters::new(0.0) };
    }
    Meters::new(weight.value() * span.value() * span.value() / (8.0 * t))
}

impl Undercarriage {
    /// The slack at centre distance `centres`, `taken` of it by what lies between the chain and its wheels; `None` where
    /// the belt does not close.
    fn slack(&self, centres: Meters, taken: Meters) -> Option<Meters> {
        open_belt_length(self.sprocket, self.idler, centres).map(|taut| self.chain - taut - taken)
    }

    /// The slack and the tension of a loop with `slack` to spare before it is pulled: a chain's hangs, a band's cords
    /// stretch as well.
    fn pulled(&self, slack: Meters) -> (Meters, Newtons) {
        let Some(cords) = self.cords.filter(|c| c.stiffness.value() > 0.0) else {
            return (slack, catenary_tension(self.weight, &self.spans, slack));
        };
        let give = self.chain.value() / cords.stiffness.value();
        let cubes: f64 = self.spans.iter().map(|l| libm::pow(l.value(), 3.0)).sum();
        let hangs = self.weight.value() * self.weight.value() * cubes / 24.0;
        let mut lo = (-slack.value() / give).max(0.0);
        let mut hi = lo + libm::cbrt(hangs / give);
        for _ in 0..64 {
            let t = 0.5 * (lo + hi);
            if t * t * (slack.value() + give * t) < hangs { lo = t } else { hi = t }
        }
        let t = 0.5 * (lo + hi);
        (Meters::new(slack.value() + give * t), Newtons::new(t))
    }

    /// The spring's compression past its preload under a load `idler` on the idler.
    #[must_use]
    pub fn recoil_under(&self, idler: Newtons) -> Meters {
        let k = self.recoil.stiffness.value();
        let over = (idler - self.recoil.preload).value();
        if k.is_nan() || k <= 0.0 {
            return if over > 0.0 { self.recoil.stroke } else { Meters::new(0.0) };
        }
        Meters::new((over / k).clamp(0.0, self.recoil.stroke.value()))
    }

    /// Where the idler settles with `grease` in the cylinder: `None` when the chain cannot be fitted even with the
    /// spring solid, or the geometry does not close.
    #[must_use]
    pub fn settle(&self, grease: CubicMeters) -> Option<Settled> {
        self.settle_over(grease, Meters::new(0.0))
    }

    /// [`Self::settle`] with `taken` of the chain's slack taken by stones and mud between it and its wheels
    /// ([`super::bridged`], [`super::caked`]): the chain tightens, and past the spring's preload drives the idler back.
    #[must_use]
    pub fn settle_over(&self, grease: CubicMeters, taken: Meters) -> Option<Settled> {
        let area = self.cylinder.value();
        let extension = if area > 0.0 { (grease.value() / area).max(0.0) } else { 0.0 };
        let at = |x: f64| -> Option<(Meters, Newtons)> {
            let centres = self.centres + Meters::new(extension - x);
            let slack = self.slack(centres, taken)?;
            Some(self.pulled(slack))
        };
        // The balance's residual: positive while the chain pulls harder than the spring holds.
        let residual = |x: f64| -> Option<f64> {
            let (_, t) = at(x)?;
            Some(2.0 * t.value() - self.recoil.preload.value() - self.recoil.stiffness.value() * x)
        };
        let stroke = self.recoil.stroke.value().max(0.0);
        let x = if residual(0.0)? <= 0.0 {
            0.0
        } else if residual(stroke)? > 0.0 {
            stroke
        } else {
            let (mut lo, mut hi) = (0.0, stroke);
            for _ in 0..64 {
                let mid = 0.5 * (lo + hi);
                if residual(mid)? > 0.0 { lo = mid } else { hi = mid }
            }
            0.5 * (lo + hi)
        };
        let (slack, tension) = at(x)?;
        if !tension.value().is_finite() {
            return None;
        }
        Some(Settled {
            grease: Meters::new(extension),
            recoil: Meters::new(x),
            centres: self.centres + Meters::new(extension - x),
            slack,
            tension,
        })
    }
}
