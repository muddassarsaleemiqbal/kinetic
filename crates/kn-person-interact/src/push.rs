//! Pushing and pulling a heavy body (`person-motion-interaction.md` §3.3; ISO 11228-2; Snook & Ciriello, "The design
//! of manual handling tasks: revised tables of maximum acceptable weights and forces", *Ergonomics* 34(9), 1991).
//!
//! The horizontal force a braced person can hold is the lesser of the muscles' limit and the boots' friction on the
//! ground, `μ N`: on dry concrete (μ 0.80) the muscles limit it, on wet ice (μ 0.10) the boots slide first.

use kn_math::det;
use kn_units::Newtons;

/// The two-handed braced push's initial peak: the middle of §3.3's 380–450 N.
pub const INITIAL: Newtons = Newtons::new(415.0);
/// The sustained push: the middle of §3.3's 220–280 N.
pub const SUSTAINED: Newtons = Newtons::new(250.0);

/// The push a person can hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Push {
    /// At first.
    pub initial: Newtons,
    /// Held.
    pub sustained: Newtons,
    /// Whether the boots' friction, not the muscles, sets it.
    pub slips: bool,
}

/// The push of a person whose boots press the ground with `normal` (their weight, plus what they carry) on ground of
/// friction `friction` against the boot, at fresh share `fresh` (0 to 1).
#[must_use]
pub fn push(friction: f64, normal: Newtons, fresh: f64) -> Push {
    let traction = det::max(friction, 0.0) * det::max(normal.value(), 0.0);
    let fresh = det::clamp(fresh, 0.0, 1.0);
    let (initial, sustained) = (INITIAL.value() * fresh, SUSTAINED.value() * fresh);
    Push {
        initial: Newtons::new(det::min(initial, traction)),
        sustained: Newtons::new(det::min(sustained, traction)),
        slips: traction < sustained,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// PER-13 (b): the 80 kg person (784.5 N) on dry concrete holds 250 N, the muscles' limit; on wet ice the boots
    /// slide at 78.5 N.
    #[test]
    fn per13b_concrete_and_ice() {
        let weight = Newtons::new(80.0 * 9.806_65);
        let concrete = push(0.80, weight, 1.0);
        assert!((concrete.sustained.value() - 250.0).abs() < 1e-9 && !concrete.slips);
        let ice = push(0.10, weight, 1.0);
        assert!((ice.sustained.value() - 78.4532).abs() < 1e-9 && ice.slips);
    }
}
