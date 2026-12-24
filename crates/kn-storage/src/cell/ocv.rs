//! A cell's open-circuit voltage against its state of charge: 21 points from 0 to 1 in steps of 0.05, joined by a
//! monotone cubic (Fritsch & Carlson, "Monotone piecewise cubic interpolation", *SIAM J. Numer. Anal.* 17(2), 1980),
//! plus its entropic coefficient `dE/dT` (Plett, *Battery Management Systems*, vol. 1, 2015, §2.3).
//!
//! The monotone cubic never overshoots between points, so a flat plateau (LFP's 3.2–3.3 V) never grows a false bump
//! that would make the voltage fall as the cell charges.

/// Points in a table.
pub const POINTS: usize = 21;

/// The spacing of the table's states of charge.
const STEP: f64 = 0.05;

/// The reference temperature of the table, 25 °C.
pub const T_REF: f64 = 298.15;

/// The temperatures, K, over which the cell laws were fitted, −40 to 80 °C: outside them every
/// temperature law (the entropic slope, Arrhenius impedance, self-discharge) holds its edge value, so a cell
/// in runaway at 1000 °C neither loses all resistance nor leaks its charge in a step (`decisions.md` §186).
pub const FITTED: (f64, f64) = (233.15, 353.15);

/// `t` held inside [`FITTED`].
#[must_use]
pub fn fitted(t: f64) -> f64 {
    kn_math::det::clamp(t, FITTED.0, FITTED.1)
}

/// An open-circuit voltage table and its slopes.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ocv {
    volts: [f64; POINTS],
    slopes: [f64; POINTS],
    /// The entropic coefficient `dE/dT`, V/K.
    entropic: f64,
}

/// `v[k]`, or zero out of range.
fn at(v: &[f64; POINTS], k: usize) -> f64 {
    v.get(k).copied().unwrap_or(0.0)
}

/// `k` as a number.
fn real(k: usize) -> f64 {
    f64::from(u32::try_from(k).unwrap_or(0))
}

impl Ocv {
    /// A table of `volts` at states of charge 0, 0.05, …, 1, rising, at 25 °C, with its entropic coefficient in V/K.
    #[must_use]
    pub fn new(volts: [f64; POINTS], entropic: f64) -> Self {
        // Secants, then Fritsch and Carlson's slopes: the mean of the neighbouring secants, zero at a turn, scaled
        // into the circle of radius 3 where they would overshoot.
        let mut secant = [0.0; POINTS];
        for (k, s) in secant.iter_mut().enumerate().take(POINTS - 1) {
            *s = (at(&volts, k + 1) - at(&volts, k)) / STEP;
        }
        let mut slopes = [0.0; POINTS];
        for (k, m) in slopes.iter_mut().enumerate() {
            *m = if k == 0 {
                at(&secant, 0)
            } else if k == POINTS - 1 {
                at(&secant, POINTS - 2)
            } else {
                let (a, b) = (at(&secant, k - 1), at(&secant, k));
                if a * b <= 0.0 { 0.0 } else { 0.5 * (a + b) }
            };
        }
        for k in 0..POINTS - 1 {
            let d = at(&secant, k);
            if d == 0.0 {
                if let Some(m) = slopes.get_mut(k) {
                    *m = 0.0;
                }
                if let Some(m) = slopes.get_mut(k + 1) {
                    *m = 0.0;
                }
                continue;
            }
            let (alpha, beta) = (at(&slopes, k) / d, at(&slopes, k + 1) / d);
            let r = alpha * alpha + beta * beta;
            if r > 9.0 {
                let tau = 3.0 / libm::sqrt(r);
                if let Some(m) = slopes.get_mut(k) {
                    *m = tau * alpha * d;
                }
                if let Some(m) = slopes.get_mut(k + 1) {
                    *m = tau * beta * d;
                }
            }
        }
        Self { volts, slopes, entropic }
    }

    /// The open-circuit voltage at state of charge `z` (clamped to [0, 1]) and temperature `t` (K).
    #[must_use]
    pub fn volts(&self, z: f64, t: f64) -> f64 {
        let z = kn_math::det::clamp(z, 0.0, 1.0);
        // The segment holding z: the uniform grid's own by division, put right where the quotient rounded over a point.
        let near = kn_units::floor_u64(z / STEP).and_then(|k| usize::try_from(k).ok()).unwrap_or(0);
        let mut lo = near.min(POINTS - 2);
        if real(lo) * STEP > z {
            lo = lo.saturating_sub(1);
        } else if lo + 2 < POINTS && real(lo + 1) * STEP <= z {
            lo += 1;
        }
        let hi = lo + 1;
        let s = (z - real(lo) * STEP) / STEP;
        let (s2, s3) = (s * s, s * s * s);
        let h00 = 2.0 * s3 - 3.0 * s2 + 1.0;
        let h10 = s3 - 2.0 * s2 + s;
        let h01 = -2.0 * s3 + 3.0 * s2;
        let h11 = s3 - s2;
        let v = h00 * at(&self.volts, lo)
            + h10 * STEP * at(&self.slopes, lo)
            + h01 * at(&self.volts, hi)
            + h11 * STEP * at(&self.slopes, hi);
        v + self.entropic * (fitted(t) - T_REF)
    }

    /// The entropic coefficient `dE/dT` at temperature `t` (K), V/K: zero outside [`FITTED`], where the
    /// voltage holds.
    #[must_use]
    pub fn entropic(&self, t: f64) -> f64 {
        if t < FITTED.0 || t > FITTED.1 { 0.0 } else { self.entropic }
    }

    /// The voltage at full charge, 25 °C.
    #[must_use]
    pub fn full(&self) -> f64 {
        at(&self.volts, POINTS - 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The table's points are kept, and a flat stretch stays flat between them (no overshoot).
    #[test]
    fn the_cubic_passes_its_points_and_never_overshoots() {
        let mut v = [3.3; POINTS];
        v[0] = 2.5;
        v[1] = 3.1;
        v[POINTS - 1] = 3.6;
        let ocv = Ocv::new(v, 0.0);
        for (k, &want) in v.iter().enumerate() {
            assert!((ocv.volts(real(k) * STEP, T_REF) - want).abs() < 1e-12);
        }
        for i in 0..=1000 {
            let z = f64::from(i) / 1000.0;
            let got = ocv.volts(z, T_REF);
            if (0.05..=0.95).contains(&z) {
                assert!((3.1..=3.3 + 1e-12).contains(&got), "{z}: {got}");
            }
        }
    }
}
