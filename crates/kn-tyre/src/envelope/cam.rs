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
        self.height * (1.0 - libm::pow(1.0 - libm::pow(t, self.order), 1.0 / self.order))
    }

    /// Where the contour's slope is `s`, from the centre.
    pub(super) fn foot(&self, s: f64) -> f64 {
        let c = self.order;
        let r = libm::pow(s.abs() * self.length / self.height, 1.0 / (c - 1.0));
        let u = self.length * r / libm::pow(1.0 + libm::pow(r, c), 1.0 / c);
        if s < 0.0 { -u } else { u }
    }

    /// The highest the cam's centre is lifted at `centre` over the profile `points`, sorted by `x` (a vertical step
    /// is two points at one `x`), read only within the cam's length; `None` if no point lies under it.
    #[must_use]
    pub fn lift(&self, centre: f64, points: &[(f64, f64)]) -> Option<f64> {
        let (lo, hi) = (centre - self.length, centre + self.length);
        let lift = |x: f64, z: f64| z - self.shape(x - centre);
        let mut best: Option<f64> = None;
        let mut take = |v: f64| best = Some(best.map_or(v, |b: f64| b.max(v)));
        for (i, &(x, z)) in points.iter().enumerate() {
            if x >= lo && x <= hi {
                take(lift(x, z));
            }
            let Some(&(x1, z1)) = points.get(i + 1) else { break };
            let (a, b) = (x.max(lo), x1.min(hi));
            if x1 <= x || b <= a {
                continue;
            }
            let s = (z1 - z) / (x1 - x);
            let at = |p: f64| z + s * (p - x);
            take(lift(a, at(a)));
            take(lift(b, at(b)));
            let p = centre + self.foot(s);
            if p > a && p < b {
                take(lift(p, at(p)));
            }
        }
        best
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
