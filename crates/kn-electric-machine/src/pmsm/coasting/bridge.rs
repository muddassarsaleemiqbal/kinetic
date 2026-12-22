//! What a spinning magnet machine drives through six diodes into a steady voltage, found by running that circuit.
//!
//! The circuit is the machine's `d–q` equations, its resistance left out, with each terminal on whichever rail its current
//! runs to, run to its steady state (SciPy's LSODA, 30 cycles a point; `tests` runs it again in Rust). In its own units it has two
//! numbers: `ξ = L_q / L_d`, and `u = V / E`, the bridge's six-step fundamental `V = (2/π)(V_dc + 2 V_knee)` over the magnets'
//! voltage. The table holds the current as a share of the shorted machine's `E / X_d`: it is all of it into nothing (`u` = 0),
//! and none once the diodes no longer reach over the link, `u = 2√3/π`.
//!
//! The usual closed form takes the current to be a sine in phase with `V`: it is 9 % high for equal inductances at `u` = 2/3 and
//! 65 % at 0.9, and has a machine of `ξ` over 2 go on generating below where it starts. The circuit does that only from about
//! `ξ` = 3.5: the rows from there on hold what a machine already generating carries.

/// The saliencies of [`SHARE`]'s rows.
const XI: [f64; 8] = [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0];
/// The voltages of its columns.
const U: [f64; 16] =
    [0.0, 0.2, 0.4, 0.6, 0.7, 0.8, 0.85, 0.9, 0.925, 0.95, 0.975, 1.0, 1.025, 1.05, 1.075, 1.102_657_790_843_584_9];
/// The current, a share of `E / X_d`.
const SHARE: [[f64; 16]; 8] = [
    [
        1.0, 0.9757, 0.8987, 0.7534, 0.6416, 0.4821, 0.3744, 0.2686, 0.2190, 0.1718, 0.1270, 0.0848, 0.0456, 0.0123,
        0.0054, 0.0,
    ],
    [
        1.0, 0.9793, 0.9131, 0.7852, 0.6836, 0.5317, 0.4174, 0.2917, 0.2349, 0.1821, 0.1332, 0.0881, 0.0467, 0.0099,
        0.0045, 0.0,
    ],
    [
        1.0, 0.9828, 0.9279, 0.8225, 0.7392, 0.6149, 0.5188, 0.3623, 0.2805, 0.2092, 0.1476, 0.0945, 0.0486, 0.0091,
        0.0041, 0.0,
    ],
    [
        1.0, 0.9854, 0.9393, 0.8519, 0.7845, 0.6883, 0.6194, 0.5153, 0.4195, 0.2839, 0.1818, 0.1073, 0.0518, 0.0089,
        0.0038, 0.0,
    ],
    [
        1.0, 0.9874, 0.9478, 0.8739, 0.8183, 0.7421, 0.6910, 0.6236, 0.5781, 0.5137, 0.3290, 0.1400, 0.0574, 0.0090,
        0.0036, 0.0,
    ],
    [
        1.0, 0.9889, 0.9544, 0.8906, 0.8436, 0.7811, 0.7410, 0.6916, 0.6615, 0.6256, 0.5797, 0.5092, 0.0697, 0.0091,
        0.0035, 0.0,
    ],
    [
        1.0, 0.9901, 0.9595, 0.9035, 0.8629, 0.8102, 0.7773, 0.7383, 0.7156, 0.6900, 0.6603, 0.6246, 0.5779, 0.4960,
        0.0033, 0.0,
    ],
    [
        1.0, 0.9918, 0.9670, 0.9222, 0.8904, 0.8503, 0.8262, 0.7987, 0.7833, 0.7667, 0.7486, 0.7286, 0.7062, 0.6808,
        0.6510, 0.0,
    ],
];

/// Where a machine not yet generating starts to, whatever its saliency.
pub(super) const STARTS: f64 = 1.04;

/// Where `x` falls among rising `at`: the index below it and the share of the way to the next, held at the ends.
fn between(at: &[f64], x: f64) -> (usize, f64) {
    let last = at.len().saturating_sub(2);
    let k = at.iter().skip(1).position(|&a| x < a).unwrap_or(last).min(last);
    match (at.get(k), at.get(k + 1)) {
        (Some(&a), Some(&b)) if b > a => (k, kn_math::det::clamp((x - a) / (b - a), 0.0, 1.0)),
        _ => (k, 0.0),
    }
}

/// The share of its shorted current a machine of saliency `xi` drives into a bridge at `u`, along straight lines between the
/// table's points.
pub(super) fn share(xi: f64, u: f64) -> f64 {
    let ((row, down), (col, along)) = (between(&XI, xi), between(&U, u));
    let on = |r: usize| {
        let at = |c: usize| SHARE.get(r).and_then(|s| s.get(c)).copied().unwrap_or(0.0);
        at(col) + along * (at(col + 1) - at(col))
    };
    on(row) + down * (on(row + 1) - on(row))
}
