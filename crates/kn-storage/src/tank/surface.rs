//! A box tank's free surface under a steady specific force: the plane, normal to the force, that holds the liquid's
//! volume exactly, wherever it cuts the walls, floor or roof.
//!
//! Along the force the liquid fills everything below the plane `n · p = d`. Written as a height over the floor,
//! `s(x, z) = (d − n_x x − n_z z) / n_y + H/2`, the depth at `(x, z)` is `clamp(s, 0, H)`. Its integral across `z` is
//! closed form (the clamp's antiderivative is piecewise quadratic), and that is itself piecewise quadratic in `x`
//! between the four places a corner line crosses the floor or roof, so Simpson's rule on each piece is exact. The
//! volume rises monotonically with `d`; the plane is found by the Illinois method to 1e-12 of the tank's size.

use kn_math::DVec3;

/// `∫ clamp(u, 0, h) du` from 0 to `u`.
fn ramp(u: f64, h: f64) -> f64 {
    if u <= 0.0 {
        0.0
    } else if u < h {
        0.5 * u * u
    } else {
        h * (u - 0.5 * h)
    }
}

/// The plane's height form over a box of `size`: `s(x, z) = a + b x + c z`, measured from the floor; the box's own
/// `y` is flipped when the force points down (the liquid then lies against the roof, which is the floor here).
#[derive(Clone, Copy, Debug)]
struct Height {
    a: f64,
    b: f64,
    c: f64,
}

/// The smallest `|n_y|` the height form divides by: a plane steeper than this is taken as this steep.
const STEEPEST: f64 = 1e-9;

impl Height {
    fn new(n: DVec3, d: f64, size: DVec3) -> Self {
        let ny = kn_math::det::max(n.y.abs(), STEEPEST);
        Self { a: d / ny + 0.5 * size.y, b: -n.x / ny, c: -n.z / ny }
    }

    /// The liquid's cross-section at `x`: `∫ clamp(s, 0, H) dz` across the box.
    fn section(&self, x: f64, size: DVec3) -> f64 {
        let (h, half) = (size.y, 0.5 * size.z);
        let u = self.a + self.b * x;
        if self.c.abs() * size.z <= 1e-12 * h {
            return kn_math::det::clamp(u, 0.0, h) * size.z;
        }
        (ramp(u + self.c * half, h) - ramp(u - self.c * half, h)) / self.c
    }

    /// The liquid's volume: Simpson's rule on each piece between kinks.
    fn volume(&self, size: DVec3) -> f64 {
        let (h, hx, hz) = (size.y, 0.5 * size.x, 0.5 * size.z);
        let mut cuts = [-hx, hx, hx, hx, hx, hx];
        if self.b.abs() > 0.0 {
            let mut k = 1;
            for edge in [-hz, hz] {
                for level in [0.0, h] {
                    let x = (level - self.a - self.c * edge) / self.b;
                    if let Some(slot) = cuts.get_mut(k) {
                        *slot = kn_math::det::clamp(x, -hx, hx);
                    }
                    k += 1;
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        cuts.iter().zip(cuts.iter().skip(1)).fold(0.0, |sum, (&x0, &x1)| {
            let mid = 0.5 * (x0 + x1);
            sum + (x1 - x0) / 6.0 * (self.section(x0, size) + 4.0 * self.section(mid, size) + self.section(x1, size))
        })
    }
}

/// The liquid's volume below the plane `n · p ≤ d` (tank frame, from the box's centre) in a box of `size`.
#[must_use]
pub fn volume(n: DVec3, d: f64, size: DVec3) -> f64 {
    Height::new(n, d, size).volume(size)
}

/// The plane offset `d` along unit normal `n` that holds `liquid` (m³) in a box of `size`.
#[must_use]
pub fn level(n: DVec3, liquid: f64, size: DVec3) -> f64 {
    let full = size.x * size.y * size.z;
    let reach = 0.5 * (n.x.abs() * size.x + n.y.abs() * size.y + n.z.abs() * size.z);
    if liquid <= 0.0 {
        return -reach;
    }
    if liquid >= full {
        return reach;
    }
    let f = |d: f64| volume(n, d, size) - liquid;
    let (mut lo, mut hi) = (-reach, reach);
    let (mut flo, mut fhi) = (-liquid, full - liquid);
    let mut side = 0_i8;
    let tolerance = 1e-12 * size.max_element();
    for _ in 0..200 {
        let d = (lo * fhi - hi * flo) / (fhi - flo);
        let fd = f(d);
        if fd > 0.0 {
            hi = d;
            fhi = fd;
            if side == 1 {
                flo *= 0.5;
            }
            side = 1;
        } else {
            lo = d;
            flo = fd;
            if side == -1 {
                fhi *= 0.5;
            }
            side = -1;
        }
        if hi - lo <= tolerance || fd == 0.0 {
            return d;
        }
    }
    0.5 * (lo + hi)
}
