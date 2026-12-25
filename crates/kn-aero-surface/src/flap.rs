//! A plain hinged flap, aileron, elevator or rudder: its lift and moment increments and its hinge moment, by thin
//! airfoil theory (§2.3; Glauert, *Theoretical relationships for an aerofoil with hinged flap*, ARC R&M 1095, 1927;
//! Anderson, *Fundamentals of Aerodynamics*, §4.8; Etkin & Reid, *Dynamics of Flight*, 1996, ch. 2).
//!
//! With the hinge at `x/c = 1 − E` and `cos θ_f = 2E − 1`, the flap deflected by `δ` (trailing edge down positive):
//!
//! ```text
//! Δc_l    = a₀ τ η δ,                      τ = 1 − (θ_f − sin θ_f)/π
//! Δc_m,c/4 = −½ sin θ_f (1 − cos θ_f) η δ   (π/4 (A₂ − A₁))
//! C_h     = b₁ α + b₂ η δ,                 positive trailing edge down, on the flap's own chord
//! b₁ = −I_α / 4E²,   b₂ = −((π − θ_f)/π · I_α + I_δ) / 4E²
//! I_α = 4 ((π − θ_f)(cos θ_f − ½) + sin θ_f (1 − ½ cos θ_f)),   I_δ = (2 sin θ_f/π)(cos θ_f (π − θ_f) + sin θ_f)
//! ```
//!
//! `I_α` and `I_δ` are the thin-airfoil pressure difference `Δc_p` times the arm to the hinge integrated over the flap,
//! for unit α and for the flap's own camber; `I_δ`'s logarithmic part (the sum `Σ sin nθ_f sin nθ / n`) integrates in
//! closed form by parts. §2.3's `ΔC_m` carries a ¼ where thin-airfoil theory gives ½; this is the latter. `η` is the
//! flap's effectiveness, 1 for thin-airfoil theory; real flaps lose some past 10–15° (it is the builder's number).
//!
//! **A trim tab** is a flap on the flap: set by `δ_t` to it, it bends the section again at its own hinge `θ_t`, adding its own `τ` and moment, and its suction
//! turns the flap about the flap's hinge by `C_h = b₃ δ_t`. That is a tenth of the lift for more of the hinge moment, which is how a small tab holds a large surface.
//! The same integral with the tab's camber over the flap, `D = cos θ_f − cos θ_t`:
//!
//! ```text
//! b₃ = −((π − θ_t)/π · I_α + I_t) / 4E²
//! I_t = (2/π) (D² ln |sin ½(θ_f + θ_t) / sin ½(θ_f − θ_t)| + sin θ_t (2 D (π − θ_f) + cos θ_t (π − θ_f) + sin θ_f))
//! ```

//!
//! **At any angle.** Those are attached flow's. Where the section has stalled the flap is a part of a plate in a separated stream, whose pressure is much the
//! same all over it (Viterna & Corrigan's `C_D,max sin α` square to it, [`crate::section`]), at the flap's own angle: `C_h = −½ C_D,max sin(α + ηδ)`.
//! In a stream from behind, a parked aircraft's in a tail wind or one that slides back, the flap is the nose, and thin-airfoil theory has the greatest of the
//! suction on it: with `α' = π − α`,
//!
//! ```text
//! C_h = −(0.7/E²) (I_r α' − ((π − θ_f)/π · I_r − ¼ I_δ) η δ),   I_r = (π − θ_f)(cos θ_f + ½) + sin θ_f (1 + ½ cos θ_f)
//! ```
//!
//! with the 0.7 that a section keeps of its lift backwards. A flap set down is then blown further down, which is why a parked aircraft's are locked.
//! Between the three it goes as the section's own flow does. The tab is left out of the last two.

use core::f64::consts::PI;

use kn_math::det;
use kn_units::Radians;

use crate::{Section, section::REVERSED, section::wrap};

/// A trim tab at a flap's trailing edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tab {
    /// Its chord over the section's chord.
    pub chord_ratio: f64,
    /// Its setting to the flap, trailing edge down positive.
    pub deflection: Radians,
}

/// A plain flap on a strip.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flap {
    /// Flap chord over the section's chord, `E`.
    pub chord_ratio: f64,
    /// Deflection, trailing edge down positive (read from the hinge joint each step).
    pub deflection: Radians,
    /// Effectiveness `η`, 1 for thin-airfoil theory.
    pub effectiveness: f64,
    /// Its trim tab, if it has one.
    pub tab: Option<Tab>,
}

/// The hinge angle of a flap of `ratio` of the chord.
fn hinge(ratio: f64) -> f64 {
    det::acos(det::clamp(2.0 * ratio - 1.0, -1.0, 1.0))
}

/// The zero-lift angle's fall and the quarter-chord moment's change for each radian a flap hinged at `theta` is turned.
fn bends(theta: f64) -> (f64, f64) {
    (1.0 - (theta - det::sin(theta)) / PI, -0.5 * det::sin(theta) * (1.0 - det::cos(theta)))
}

/// `I_α` of a flap hinged at `theta`: thin-airfoil theory's pressure for unit angle of attack about its hinge.
fn attack(theta: f64) -> f64 {
    4.0 * ((PI - theta) * (det::cos(theta) - 0.5) + det::sin(theta) * (1.0 - 0.5 * det::cos(theta)))
}

/// What a flap's turning, and a section's, does to the air beyond its angles' own lift and hinge moment, in Theodorsen's coefficients for a hinge
/// `c = −cos θ_f` half chords behind the middle (NACA Report 496, 1935, the `T` of its appendix), for the half chord `b`, the airspeed `V` and a metre of
/// span; the lift upward, the moments nose up and trailing edge down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rates {
    /// The air's speed square to the chord that a flap turning at `β̇` is worth to the lift, a share of `b β̇`: `T₁₁/2π`.
    pub wash: f64,
    /// The lift of the air it moves, a share of `ρ b² V β̇`: `−T₄`.
    pub lift: f64,
    /// Its moment about the middle of the chord, a share of `ρ b³ V β̇`: `T₈ − T₁ + c T₄ − ½ T₁₁`.
    pub moment: f64,
    /// The hinge moment of the section's own pitching at `α̇`, a share of `ρ b³ V α̇`: `T₁ + ½ T₄ + ⅓ (1 − c²)^{3/2}`.
    pub pitched: f64,
    /// The hinge moment of the flap's turning, a share of `ρ b³ V β̇`: `T₄ T₁₁/2π`.
    pub turned: f64,
    /// The inertia of the air it turns with it about its hinge, a share of `ρ b⁴`: `−T₃/π`.
    pub inertia: f64,
}

impl Flap {
    /// [`Rates`] for this flap.
    #[must_use]
    pub fn rates(&self) -> Rates {
        let theta = self.hinge();
        let c = -det::cos(theta);
        // `√(1 − c²)` and `arccos c`.
        let (s, turn) = (det::sin(theta), PI - theta);
        let t1 = -(2.0 + c * c) * s / 3.0 + c * turn;
        let t3 = -(0.125 + c * c) * turn * turn + 0.25 * c * s * turn * (7.0 + 2.0 * c * c)
            - 0.125 * (1.0 - c * c) * (5.0 * c * c + 4.0);
        let t4 = c * s - turn;
        let t8 = -(2.0 * c * c + 1.0) * s / 3.0 + c * turn;
        let t11 = turn * (1.0 - 2.0 * c) + s * (2.0 - c);
        Rates {
            wash: t11 / (2.0 * PI),
            lift: -t4,
            moment: t8 - t1 + c * t4 - 0.5 * t11,
            pitched: t1 + 0.5 * t4 + s * s * s / 3.0,
            turned: t4 * t11 / (2.0 * PI),
            inertia: -t3 / PI,
        }
    }

    /// A flap of chord ratio `chord_ratio`, undeflected, with thin-airfoil effectiveness.
    #[must_use]
    pub const fn new(chord_ratio: f64) -> Self {
        Self { chord_ratio, deflection: Radians::new(0.0), effectiveness: 1.0, tab: None }
    }

    /// The hinge angle `θ_f`.
    fn hinge(&self) -> f64 {
        hinge(self.chord_ratio)
    }

    /// Glauert's flap effectiveness factor `τ = ∂α₀/∂δ`.
    #[must_use]
    pub fn tau(&self) -> f64 {
        bends(self.hinge()).0
    }

    /// The section with this flap set: its zero-lift angle moved by `−τ η δ` (so its stall comes sooner with the flap
    /// down, as a real flap's does) and its quarter-chord moment by `Δc_m`.
    #[must_use]
    pub fn applied(&self, section: Section) -> Section {
        let (tau, pitches) = bends(self.hinge());
        let delta = self.effectiveness * self.deflection.value();
        let (tabs, turns) = self.tab.map_or((0.0, 0.0), |t| {
            let (tau, pitches) = bends(hinge(t.chord_ratio));
            let delta = self.effectiveness * t.deflection.value();
            (tau * delta, pitches * delta)
        });
        let moment = pitches * delta + turns;
        Section {
            zero_lift: Radians::new(section.zero_lift.value() - tau * delta - tabs),
            moment: section.moment + moment,
            ..section
        }
    }

    /// The hinge moment's slopes `(b₁, b₂)`, per radian of angle of attack and of deflection.
    #[must_use]
    pub fn hinge_slopes(&self) -> (f64, f64) {
        let theta = self.hinge();
        let (sin, cos) = det::sin_cos(theta);
        let i_alpha = attack(theta);
        let i_delta = 2.0 * sin / PI * (cos * (PI - theta) + sin);
        let e2 = 4.0 * self.chord_ratio * self.chord_ratio;
        (-i_alpha / e2, -((PI - theta) / PI * i_alpha + i_delta) / e2)
    }

    /// The hinge moment's slope with its tab's setting, `b₃`, per radian; nothing without one.
    #[must_use]
    pub fn tab_slope(&self) -> f64 {
        let Some(tab) = self.tab else { return 0.0 };
        let (flap, tab) = (self.hinge(), hinge(tab.chord_ratio.min(self.chord_ratio)));
        let (apart, open) = (det::cos(flap) - det::cos(tab), PI - flap);
        let between = det::sin(0.5 * (tab - flap)).abs();
        let peak =
            if between > 1e-9 { apart * apart * det::ln(det::sin(0.5 * (flap + tab)).abs() / between) } else { 0.0 };
        let camber = det::sin(tab) * (2.0 * apart * open + det::cos(tab) * open + det::sin(flap));
        let i_tab = 2.0 / PI * (peak + camber);
        -((PI - tab) / PI * attack(flap) + i_tab) / (4.0 * self.chord_ratio * self.chord_ratio)
    }

    /// The hinge moment coefficient on `section`, which has this flap set in it, at any angle of attack `alpha` and Mach number `mach`.
    #[must_use]
    pub fn hinge_on(&self, section: &Section, alpha: Radians, mach: f64) -> f64 {
        let (ahead, back) = section.follows(alpha.value(), mach);
        let mut sum = if ahead > 0.0 { ahead * self.hinge_coefficient(alpha) } else { 0.0 };
        let set = self.effectiveness * self.deflection.value();
        let apart = 1.0 - ahead - back;
        if apart > 0.0 {
            sum -= apart * 0.5 * section.square_on() * det::sin(alpha.value() + set);
        }
        if back > 0.0 {
            let (by_angle, by_set) = self.backwards();
            sum += back * (by_angle * wrap(PI - alpha.value()) + by_set * set);
        }
        sum
    }

    /// The hinge moment's slopes in a stream from behind, per radian of the angle it comes at, `π − α`, and of deflection.
    fn backwards(&self) -> (f64, f64) {
        let theta = self.hinge();
        let (sin, cos) = det::sin_cos(theta);
        let open = PI - theta;
        let nose = open * (cos + 0.5) + sin * (1.0 + 0.5 * cos);
        let camber = 0.5 * sin / PI * (cos * open + sin);
        let share = REVERSED / (self.chord_ratio * self.chord_ratio);
        (-share * nose, share * (open / PI * nose - camber))
    }

    /// The attached flow's hinge moment coefficient at angle of attack `alpha` (on the flap's chord; positive trailing edge down).
    #[must_use]
    pub fn hinge_coefficient(&self, alpha: Radians) -> f64 {
        let (b1, b2) = self.hinge_slopes();
        let tab = self.tab.map_or(0.0, |t| t.deflection.value());
        b1 * alpha.value() + self.effectiveness * (b2 * self.deflection.value() + self.tab_slope() * tab)
    }
}

#[cfg(test)]
mod tests;
