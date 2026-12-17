//! The elliptic cam and the tandem pair. A cam is the super-ellipse
//!
//! ```text
//! (u / a_e)^c_e + (1 − z / b_e)^c_e = 1,        z(u) = b_e (1 − (1 − |u / a_e|^c_e)^(1/c_e))
//! ```
//!
//! its lowest point at `u = 0`. Rolled over the road profile, its centre rides at the highest `road(x) − z(x − x_c)`;
//! two cams `l_s` apart give the effective height (their mean) and slope (their difference over `l_s`). The cam's
//! constants are MF-Swift's usual ones for a car tyre (§174): `a_e = 1.0275 r₀`, `b_e = r₀`, `c_e = 1.8`, and
//! `l_s = 0.8 · 2a` at the nominal load.
//!
//! On a straight piece of the profile of slope `s`, `road − z` is concave, so its highest point is an end or where
//! `z′(u) = s`. That inverts in closed form: with `r = (|s| a_e / b_e)^(1/(c_e − 1))`, `|u| = a_e r / (1 + r^c_e)^(1/c_e)`.

use kn_units::Meters;

/// One elliptic cam.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cam {
    /// Its half-length `a_e`.
    pub length: f64,
    /// Its height `b_e`.
    pub height: f64,
    /// Its order `c_e`.
    pub order: f64,
}

impl Cam {
    /// The cam of a tyre of free radius `free`.
    #[must_use]
    pub fn of(free: Meters) -> Self {
        let r = free.value().max(1e-6);
        Self { length: 1.0275 * r, height: r, order: 1.8 }
    }

    /// The cam's contour above its lowest point at `u` from its centre; its height past its ends.
    #[must_use]
    pub fn shape(&self, u: f64) -> f64 {
        let t = (u.abs() / self.length).min(1.0);
        if t == 0.0 {
            return 0.0;
        }
        self.height * (1.0 - libm::pow(1.0 - libm::pow(t, self.order), 1.0 / self.order))
    }

    /// Where the contour's slope is `s`, from the centre.
    pub(super) fn foot(&self, s: f64) -> f64 {
        if s == 0.0 {
            return 0.0;
        }
        let c = self.order;
        let r = libm::pow(s.abs() * self.length / self.height, 1.0 / (c - 1.0));
        let u = self.length * r / libm::pow(1.0 + libm::pow(r, c), 1.0 / c);
        if s < 0.0 { -u } else { u }
    }

    /// The highest the cam's centre is lifted at `centre` over the profile `points`, sorted by `x` (a vertical step
    /// is two points at one `x`), read only within the cam's length; `None` if no point lies under it.
    ///
    /// The piece under the centre goes first; then any piece or point no higher than the best so far is skipped, as
    /// `road − z ≤ road` (`z ≥ 0`). On level ground that leaves one piece and no powers.
    #[must_use]
    pub fn lift(&self, centre: f64, points: &[(f64, f64)]) -> Option<f64> {
        let mut best: Option<f64> = None;
        let under = points.windows(2).position(|w| matches!(w, [(x0, _), (x1, _)] if *x0 <= centre && centre <= *x1));
        if let Some(i) = under {
            self.piece(centre, points.get(i..i + 2).unwrap_or(&[]), &mut best);
        }
        let beaten = |z: f64, best: Option<f64>| best.is_some_and(|b| z <= b);
        for (i, &(x, z)) in points.iter().enumerate() {
            if (x - centre).abs() <= self.length && !beaten(z, best) {
                Self::take(&mut best, z - self.shape(x - centre));
            }
            let pair = points.get(i..i + 2).unwrap_or(&[]);
            if Some(i) != under && matches!(pair, [(_, z0), (_, z1)] if !beaten(z0.max(*z1), best)) {
                self.piece(centre, pair, &mut best);
            }
        }
        best
    }

    /// Keeps the higher of `best` and `v`.
    fn take(best: &mut Option<f64>, v: f64) {
        *best = Some(best.map_or(v, |b| b.max(v)));
    }

    /// The highest lift over one straight piece `[(x, z), (x₁, z₁)]`, clipped to the cam: at its foot, or the end
    /// nearer it.
    fn piece(&self, centre: f64, pair: &[(f64, f64)], best: &mut Option<f64>) {
        let [(x, z), (x1, z1)] = pair else { return };
        let (x, z, x1, z1) = (*x, *z, *x1, *z1);
        let (a, b) = (x.max(centre - self.length), x1.min(centre + self.length));
        if x1 <= x || b <= a {
            return;
        }
        let s = (z1 - z) / (x1 - x);
        let lift = |p: f64| z + s * (p - x) - self.shape(p - centre);
        // Concave on the piece: an interior foot is its top; otherwise the nearer end is.
        let p = centre + self.foot(s);
        let top = if p <= a {
            a
        } else if p >= b {
            b
        } else {
            p
        };
        Self::take(best, lift(top));
    }
}

/// Two cams `base` apart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TandemCam {
    /// Each cam.
    pub cam: Cam,
    /// Their spacing `l_s`.
    pub base: f64,
}

impl TandemCam {
    /// The pair of a tyre of free radius `free` and nominal half-length `half_length`.
    #[must_use]
    pub fn of(free: Meters, half_length: Meters) -> Self {
        Self { cam: Cam::of(free), base: 0.8 * 2.0 * half_length.value().max(0.0) }
    }

    /// The effective height and slope over one row's profile, `None` if the cams see nothing.
    #[must_use]
    pub fn row(&self, points: &[(f64, f64)]) -> Option<(f64, f64)> {
        let h = 0.5 * self.base;
        let front = self.cam.lift(h, points)?;
        let rear = self.cam.lift(-h, points)?;
        let slope = if self.base > 0.0 { (front - rear) / self.base } else { 0.0 };
        Some((0.5 * (front + rear), slope))
    }

    /// How far forward the samples must reach for both cams.
    #[must_use]
    pub fn reach(&self) -> f64 {
        0.5 * self.base + self.cam.length
    }
}
