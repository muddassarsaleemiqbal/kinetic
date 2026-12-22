//! Leaf springs: a stack of leaves clamped at its middle, each shorter than the one over it (`catalogue/suspension-steering.md`,
//! `leaf_spring`).
//!
//! **Rate.** Stepped leaves of one thickness bend as one plate cut to a triangle would, to the same curve everywhere, and
//! those that run the full length as a plain cantilever: at half the spring's length `l`, `k = E b t³ (3 n_f + 2 n_g) / (6 l³)`,
//! `n_f` the full-length leaves after the first and `n_g` the rest with it.
//!
//! **Friction.** The stack bent further, each leaf slides on the next. In such a stack each stepped leaf carries the end's
//! load at its own tip. The curve there turns by `x κ` at `x` from the clamp, so the two faces slide by `t x δκ` past each
//! other, and `δκ = 2 δz / l²` for the middle moving by `δz`. Over the `n − 1` tips at `x = l i / n` the friction's work,
//! `Σ μ (F/2) t x δκ` on each half, is that of a force at the middle `μ F t (n − 1) / l`: a share of the load that grows with
//! the leaves. Four leaves of 8 mm give 1.6 %, ten of 12 mm 8 %. That is this module's own sum, with the leaves' load all at
//! their tips; the bushes' and the shackle's friction is left out.
//!
//! The friction turns over a short travel as it is reversed, by Dahl's law, `dT/dz = (T_c − T sign dz) / β` (Dahl 1968, as
//! Chugh et al. 2019 write it, eq. 15).

use kn_units::{Meters, MetersPerSecond, Newtons, NewtonsPerMeter, Pascals};

use crate::Push;
use crate::spring::YOUNG;

/// Rusty or painted leaves' friction on each other: an estimate, dry steel's.
pub const DRY: f64 = 0.5;
/// Greased or plastic-shod leaves': an estimate, oiled steel's.
pub const GREASED: f64 = 0.12;
/// How far the spring moves for its friction to turn by all but a third of its way, m: an estimate, a leaf's faces' own
/// give.
const TURNS: f64 = 1.5e-3;
/// What its own steel and its eyes' bushes damp it by, over its rate, s: an estimate, 3 % of critical for a truck's bounce at
/// 2 Hz. It is what stops the last trembling, smaller than its friction turns over.
const RINGS: f64 = 5e-3;

/// A leaf spring and what its friction holds.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Leaf {
    /// Its length from eye to eye, less its clamp's.
    pub length: Meters,
    /// Its leaves' width.
    pub width: Meters,
    /// Each leaf's thickness.
    pub thickness: Meters,
    /// How many leaves after the first run its full length.
    pub full: f64,
    /// How many are stepped, the first among them.
    pub graded: f64,
    /// Its leaves' friction on each other ([`DRY`], [`GREASED`]).
    pub friction: f64,
    /// Its friction now, N at the middle, positive helping its push.
    #[serde(default)]
    pub held: f64,
}

impl Leaf {
    /// Half its length, m.
    fn half(&self) -> f64 {
        0.5 * self.length.value()
    }

    /// Its rate at the middle, both halves together.
    #[must_use]
    pub fn rate(&self) -> NewtonsPerMeter {
        let (l, t) = (self.half(), self.thickness.value());
        let leaves = 3.0 * self.full + 2.0 * self.graded;
        NewtonsPerMeter::new(YOUNG * self.width.value() * t * t * t * leaves / (6.0 * l * l * l))
    }

    /// The share of its load its friction holds.
    #[must_use]
    pub fn share(&self) -> f64 {
        self.friction * self.thickness.value() * (self.full + self.graded - 1.0).max(0.0) / self.half()
    }

    /// Bends it by `moved` since the last step, to `squeezed` from its free arch, closing at `closing`, and gives its push.
    pub fn bend(&mut self, (squeezed, moved): (Meters, Meters), closing: MetersPerSecond) -> Push {
        let (rate, z) = (self.rate().value(), squeezed.value());
        // An arch pulled past its free height hangs on its eyes and bends the other way.
        let force = rate * z;
        let most = self.share() * force.abs();
        let toward = if moved.value() == 0.0 { self.held } else { most.copysign(moved.value()) };
        self.held = (toward + (self.held - toward) * libm::exp(-moved.value().abs() / TURNS)).clamp(-most, most);
        // About here the friction gives like a stiff spring.
        let stiffness = rate + (most - self.held.abs()).max(0.0) / TURNS;
        let damping = RINGS * stiffness;
        Push { force: force + self.held + damping * closing.value(), stiffness, damping }
    }

    /// The bending stress in its stepped leaves under `force`, half of it at each end: `6 F l / (b t² (3 n_f + 2 n_g))`.
    #[must_use]
    pub fn stress(&self, force: Newtons) -> Pascals {
        let (l, t, b) = (self.half(), self.thickness.value(), self.width.value());
        let leaves = 3.0 * self.full + 2.0 * self.graded;
        Pascals::new(6.0 * force.value().abs() * l / (b * t * t * leaves))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A truck's: ten leaves 80 × 12 mm on 1.3 m, one of them full.
    fn truck() -> Leaf {
        Leaf {
            length: Meters::new(1.3),
            width: Meters::new(0.08),
            thickness: Meters::new(0.012),
            full: 1.0,
            graded: 9.0,
            friction: DRY,
            held: 0.0,
        }
    }

    #[test]
    fn a_stacks_rate_stress_and_loop() {
        let mut s = truck();
        // 206e9 × 0.08 × 1.728e-6 × 21 / (6 × 0.65³) = 363 kN/m by hand.
        assert!((s.rate().value() - 362_900.0).abs() < 500.0, "{}", s.rate().value());
        // 0.5 × 12 mm × 9 / 0.65 m = 8.3 % of the load.
        assert!((s.share() - 0.083_08).abs() < 1e-4);
        // Down 30 mm onto 100 and back up to 70: the loop is that share of the load either way.
        let still = MetersPerSecond::new(0.0);
        let go = |s: &mut Leaf, from: f64, to: f64| {
            let steps = 300_u32;
            let by = (to - from) / f64::from(steps);
            (1..=steps)
                .map(|k| s.bend((Meters::new(from + by * f64::from(k)), Meters::new(by)), still).force)
                .last()
                .unwrap()
        };
        let _ = go(&mut s, 0.0, 0.07);
        let down = go(&mut s, 0.07, 0.085);
        let _ = go(&mut s, 0.085, 0.1);
        let up = go(&mut s, 0.1, 0.085);
        let load = 362_900.0 * 0.085;
        assert!(((down - up) / (2.0 * load) - 0.083).abs() < 1e-3, "{down} {up}");
        // At rest it keeps what it held.
        assert!((s.bend((Meters::new(0.085), Meters::new(0.0)), still).force - up).abs() < 1e-6);
        // 30 kN: 6 × 30e3 × 0.65 / (0.08 × 1.44e-4 × 21) = 484 MPa.
        assert!((s.stress(Newtons::new(30e3)).value() / 1e6 - 483.6).abs() < 1.0);
    }
}
