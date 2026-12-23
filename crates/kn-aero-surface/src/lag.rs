//! How long a section's lift takes to follow its angle: Wagner's lag.
//!
//! A section that meets the air at a new angle sheds a vortex into its wake, which holds half of the new lift back until it has gone some chords
//! downstream (Wagner, "Über die Entstehung des dynamischen Auftriebes von Tragflügeln", *ZAMM* 5, 1925). R. T. Jones's two exponentials
//! give that rise within 1 % (*The Unsteady Lift of a Wing of Finite Aspect Ratio*, NACA Report 681, 1940), `s` the half chords travelled:
//!
//! ```text
//! φ(s) = 1 − 0.165 e^(−0.0455 s) − 0.335 e^(−0.3 s)
//! ```
//!
//! What lags is the air's speed square to the chord at the three-quarter chord point, the one a section's lift goes by when it turns as well as
//! moves (Theodorsen, *General Theory of Aerodynamic Instability and the Mechanism of Flutter*, NACA Report 496, 1935). Without the lag a wing
//! would seem to flutter at half the speed it does.

use kn_math::det;

/// Jones's two shares of the lift that come late, and how fast each does, per half chord travelled.
const LATE: [(f64, f64); 2] = [(0.165, 0.0455), (0.335, 0.3)];

/// The share of a new angle's lift that is there at once.
pub const AT_ONCE: f64 = 0.5;

/// A section's wake, as what its lift still goes by of the air it has met.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lag {
    /// Each of the two late parts, m/s, and the air it last met, m/s; `None` before it has met any.
    met: Option<([f64; 2], f64)>,
}

impl Lag {
    /// Moves on by `travelled` half chords, over which the air's speed square to the chord goes evenly to `across`, m/s, and returns the speed the
    /// lift goes by there. The first air it meets it has always been in.
    pub fn follow(&mut self, across: f64, travelled: f64) -> f64 {
        let (mut late, was) = self.met.unwrap_or(([across; 2], across));
        for (z, (_, rate)) in late.iter_mut().zip(LATE) {
            let x = rate * det::max(travelled, 0.0);
            // The exact answer of z' = rate (w − z) to a w that goes evenly.
            let (kept, mean) = if x > 1e-6 {
                let kept = det::exp(-x);
                (kept, (1.0 - kept) / x)
            } else {
                (1.0 - x, 1.0 - 0.5 * x)
            };
            *z = *z * kept + was * (mean - kept) + across * (1.0 - mean);
        }
        self.met = Some((late, across));
        across * AT_ONCE + late.iter().zip(LATE).map(|(z, (share, _))| z * share).sum::<f64>()
    }
}

#[cfg(test)]
mod tests {
    use super::Lag;

    /// Half the lift at once and the rest by Jones's curve (0.6655 of it after 2 half chords, 0.8786 after 10, 0.9733 after 40 by hand),
    /// however long the steps.
    #[test]
    fn a_new_angles_lift_comes_in_as_wagner_says() {
        for (step, count) in [(0.01, 4_000), (0.5, 80)] {
            let mut lag = Lag::default();
            assert!(lag.follow(0.0, step).abs() < 1e-15);
            // A step in no distance.
            assert!((lag.follow(1.0, 0.0) - 0.5).abs() < 1e-12);
            let mut at = 0.0;
            for _ in 0..count {
                at += step;
                let lift = lag.follow(1.0, step);
                let jones = 1.0 - 0.165 * kn_math::det::exp(-0.0455 * at) - 0.335 * kn_math::det::exp(-0.3 * at);
                assert!((lift - jones).abs() < 1e-9, "{at}: {lift} against {jones}");
            }
        }
    }
}
