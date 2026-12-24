//! The friction block against the energy it must never add, and its exact answers.

use super::disk_block;

/// The kinetic energy change of an impulse change `d` on slip velocities `v` with inverse mass `k`:
/// `dᵀ v + ½ dᵀ K d`.
fn energy(d: [f64; 2], v: [f64; 2], k: [f64; 3]) -> f64 {
    let kd = [k[0] * d[0] + k[1] * d[1], k[1] * d[0] + k[2] * d[1]];
    d[0] * v[0] + d[1] * v[1] + 0.5 * (d[0] * kd[0] + d[1] * kd[1])
}

/// Sticking, the slip is gone exactly; sliding, the impulse is on the disk, never adds energy, and is no worse than
/// any other point of the disk's boundary sampled every degree; a blocked direction keeps its impulse.
#[test]
fn the_block_sticks_exactly_and_slides_on_the_disk_without_adding_energy() {
    let k = [1.0 / 200.0, 0.3 / 450.0, 1.0 / 1040.0];
    // Sticking: the new velocity `v + K Δλ` is zero.
    let (a, b) = disk_block([0.0, 0.0], [0.01, -0.02], k, 1e3);
    let after = [0.01 + k[0] * a + k[1] * b, -0.02 + k[1] * a + k[2] * b];
    assert!(after[0].abs() < 1e-15 && after[1].abs() < 1e-15, "{after:?}");
    // Sliding.
    for (v, lambda, limit) in
        [([3.0, -1.0], [0.0, 0.0], 50.0), ([0.2, 4.0], [10.0, -5.0], 30.0), ([-9.0, 0.5], [3.0, 3.0], 5.0)]
    {
        let (a, b) = disk_block(lambda, v, k, limit);
        assert!(((a * a + b * b).sqrt() - limit).abs() < 1e-9 * limit, "off the disk: {a}, {b}");
        let e = energy([a - lambda[0], b - lambda[1]], v, k);
        assert!(e <= 0.0, "added {e}");
        for deg in 0..360 {
            let t = f64::from(deg).to_radians();
            let (x, y) = (limit * t.cos(), limit * t.sin());
            assert!(e <= energy([x - lambda[0], y - lambda[1]], v, k) + 1e-9, "beaten at {deg}°");
        }
    }
    // A direction the joints block (`k₁₁ = k₁₂ = 0`): the free row alone, the blocked one's impulse kept.
    let (a, b) = disk_block([0.0, 2.0], [0.4, 0.3], [0.0, 0.0, 0.01], 100.0);
    assert_eq!(a, 0.0);
    assert!((b - (2.0 - 0.3 / 0.01)).abs() < 1e-12, "{b}");
}

/// From an impulse the disk no longer holds (the normal shrank since), the block's step back onto it is still the
/// energy's minimiser over the disk, but it adds energy against the start: `K = I`, (2, 0) at no slip, radius 1, lands
/// on (1, 0), +0.5 (the round 13 review, nit 14).
#[test]
fn from_outside_the_disk_the_step_back_can_add_energy() {
    let k = [1.0, 0.0, 1.0];
    let (a, b) = disk_block([2.0, 0.0], [0.0, 0.0], k, 1.0);
    assert!((a - 1.0).abs() < 1e-12 && b.abs() < 1e-12, "{a}, {b}");
    let e = energy([a - 2.0, b], [0.0, 0.0], k);
    assert!((e - 0.5).abs() < 1e-12, "{e}");
}

/// A `K` isotropic but for rounding (a lone ball's point: diagonals 2e-17 apart, no cross term), the impulse kept from
/// a step with a larger normal outside the shrunk disk and the target on one axis: the step lands on the disk, finite
/// (its eigenvector was 0 / 0 and sent a sliding ball to NaN; round 14).
#[test]
fn a_nearly_isotropic_block_stays_finite() {
    let k = [0.106_441_203_978_656_13, 0.0, 0.106_441_203_978_656_11];
    let (a, b) = disk_block([0.0, 0.806_155_739_437_206], [0.0, -1.656_767_25], k, 0.383_721_815_650_715_06);
    assert!(a.is_finite() && b.is_finite(), "{a}, {b}");
    assert!((a.hypot(b) - 0.383_721_815_650_715_06).abs() < 1e-12, "{a}, {b}");
}

/// Friction under a normal that has all but died away: whatever the normal, down to the smallest number there is, the answer
/// is a number, no longer than the disk's radius.
#[test]
fn friction_that_dies_away_stays_a_number() {
    let k = [1.0 / 200.0, 0.0, 1.0 / 1040.0];
    for power in 0..323 {
        let limit = 10_f64.powi(-power);
        for lambda in [[0.0, 0.0], [3.0 * limit, -2.0 * limit], [20.0 * limit, 0.0]] {
            let (a, b) = disk_block(lambda, [4.0 * limit, 0.5 * limit], k, limit);
            assert!((a * a + b * b).sqrt() <= limit * (1.0 + 1e-9), "1e-{power}: {a}, {b}");
        }
    }
}
