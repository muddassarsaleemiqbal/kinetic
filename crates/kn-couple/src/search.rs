//! The rates a coupled step is linearised at when it is taken again (`docs/decisions.md`, §1XX).
//!
//! A network's ports are coupled to the world's step through lines and rows linearised at the rates they were sensed
//! at (§4, §133). Where its commit departs from that line (a relief or a valve crossed between the rate the step was
//! linearised at and the rate it ended at) the step is taken again, linearised at the rates the try ended at: the
//! world's step solves the coupled step's equations exactly on the line it is given, so each try is one Newton
//! iteration on them, `r ← m(r)`. Across a kink Newton's method can cycle (issue #110: a light rotor's pump
//! linearised with its relief open ends the step cavitating, and linearised there ends it at the relief again: 1,376,
//! −576, −34, 1,406, −576 rad/s). So once a try's residual `F = m − r` turns back against the last one's, the two
//! bracket a root, and the tries go on along the segment between their rates by the Illinois form of regula falsi
//! (Dowell and Jarratt, "A modified regula falsi method for computing the root of an equation", *BIT* 11, 1971), on
//! the residual's component along the segment, `f(θ) = F(r(θ)) · W d`, `W` each port's line's fall with its rate
//! (`d` in rates, `W d` in forces: their product is a power, the same in every port's units).

/// One coupled step's tries (see the module documentation). Made afresh each step.
#[derive(Clone, Debug, Default)]
pub struct Search {
    /// Each port's weight, `W`: its line's fall with its rate at the step's first solve (at least zero).
    weights: Vec<f64>,
    /// The last try: the rates it was linearised at and its residual.
    last: Option<(Vec<f64>, Vec<f64>)>,
    /// Once two tries bracket a root: the segment between their rates.
    bracket: Option<Bracket>,
}

/// The segment two tries bracket a root on, `r(θ) = from + θ d`, and its ends' `θ` and `f`, `f` positive at one
/// and negative at the other.
#[derive(Clone, Debug)]
struct Bracket {
    from: Vec<f64>,
    d: Vec<f64>,
    above: (f64, f64),
    below: (f64, f64),
    /// The end kept at the last two tries (Illinois: its `f` is halved when it is kept again).
    kept: Option<bool>,
    /// The `θ` the next try is linearised at.
    at: f64,
}

impl Search {
    /// A step's search, its ports weighted by `weights` (each port's line's fall with its rate; a weight that is not
    /// a positive finite number counts as zero).
    #[must_use]
    pub fn new(weights: Vec<f64>) -> Self {
        let weights = weights.into_iter().map(|w| if w.is_finite() && w > 0.0 { w } else { 0.0 }).collect();
        Self { weights, last: None, bracket: None }
    }

    /// `a · W b` over the ports.
    fn dot(&self, a: &[f64], b: &[f64]) -> f64 {
        a.iter().zip(b).zip(&self.weights).map(|((x, y), w)| x * w * y).sum()
    }

    /// The rates the next try is linearised at, from the try just made: the rates it was linearised at (`at`) and
    /// the mean rates it ended at (`ended`), a port each.
    #[must_use]
    pub fn next(&mut self, at: &[f64], ended: &[f64]) -> Vec<f64> {
        let residual: Vec<f64> = ended.iter().zip(at).map(|(m, r)| m - r).collect();
        if let Some(b) = self.bracket.as_mut() {
            let f: f64 = b.d.iter().zip(&residual).zip(&self.weights).map(|((d, x), w)| x * w * d).sum();
            b.narrow(f);
            let rates = b.rates();
            self.last = Some((at.to_vec(), residual));
            return rates;
        }
        if let Some((from, before)) = self.last.take() {
            // The last try was linearised at `from` and ended at `at` (Newton's step): `f(0) = F(from) · W d` and `f(1)
            // = F(at) · W d`, `d = at − from`.
            let d: Vec<f64> = at.iter().zip(&from).map(|(a, b)| a - b).collect();
            let (f0, f1) = (self.dot(&before, &d), self.dot(&residual, &d));
            if f0 > 0.0 && f1 < 0.0 || f0 < 0.0 && f1 > 0.0 {
                let (above, below) = if f0 > 0.0 { ((0.0, f0), (1.0, f1)) } else { ((1.0, f1), (0.0, f0)) };
                let mut b = Bracket { from, d, above, below, kept: None, at: 0.0 };
                b.at = b.falsi();
                let rates = b.rates();
                self.bracket = Some(b);
                self.last = Some((at.to_vec(), residual));
                return rates;
            }
        }
        self.last = Some((at.to_vec(), residual));
        ended.to_vec()
    }
}

impl Bracket {
    /// The regula falsi's `θ` between the ends.
    fn falsi(&self) -> f64 {
        let ((ta, fa), (tb, fb)) = (self.above, self.below);
        let t = (ta * fb - tb * fa) / (fb - fa);
        if t.is_finite() { t } else { 0.5 * (ta + tb) }
    }

    /// The rates at `θ = at`.
    fn rates(&self) -> Vec<f64> {
        self.from.iter().zip(&self.d).map(|(r, d)| r + self.at * d).collect()
    }

    /// The bracket narrowed by the try at `θ = at`, whose `f` was `f`, and the next `θ` found.
    fn narrow(&mut self, f: f64) {
        let point = (self.at, f);
        // Which end the new point replaces; the other is kept, and halved if it was kept the last time too.
        let replaces_above = f > 0.0;
        if replaces_above {
            self.above = point;
            if self.kept == Some(false) {
                self.below.1 *= 0.5;
            }
            self.kept = Some(false);
        } else {
            self.below = point;
            if self.kept == Some(true) {
                self.above.1 *= 0.5;
            }
            self.kept = Some(true);
        }
        self.at = if f == 0.0 { self.at } else { self.falsi() };
    }
}

#[cfg(test)]
mod tests;
