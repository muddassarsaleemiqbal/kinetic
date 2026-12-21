//! The clamp and the high pass.

use super::{HighPass, Tilt, soft_clamp};

/// The clamp is the identity near zero and never passes its limit.
#[test]
fn soft_clamp_bounds() {
    assert!((soft_clamp(0.001, 0.018) - 0.001).abs() < 2e-6);
    for x in [-10.0, -0.05, 0.05, 1.0, 1e9] {
        assert!(soft_clamp(x, 0.018).abs() <= 0.018);
    }
    assert_eq!(soft_clamp(1.0, 0.0), 0.0);
}

/// A step of tilt passes at once and fades with the corner's time constant; a held tilt goes to nothing.
#[test]
fn high_pass_fades_a_held_tilt() {
    let mut h = HighPass::default();
    let dt = 1.0 / 60.0;
    h.run(Tilt::default(), 0.3, dt);
    let first = h.run(Tilt { roll: 0.1, pitch: 0.0 }, 0.3, dt);
    assert!(first.roll > 0.09);
    let mut last = first;
    for _ in 0..600 {
        last = h.run(Tilt { roll: 0.1, pitch: 0.0 }, 0.3, dt);
    }
    assert!(last.roll.abs() < 1e-4, "{last:?}");
}
