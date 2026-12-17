//! The belt between two wheels: the membrane equation stepped from the span's middle to the end of the shoe under the
//! wheel, and the shooting for the middle's sinkage at which the belt meets that shoe.

use kn_terrain_soil::Bekker;

/// Steps from the span's middle to the wheel.
pub(super) const STEPS: u32 = 128;

/// What the half span needs: the soil, the belt's width and tension, the half span and the half shoe under the wheel.
#[derive(Clone, Copy, Debug)]
pub(super) struct Span {
    pub law: Bekker,
    /// `k_c / b + k_φ` at the belt's width.
    pub modulus: f64,
    pub width: f64,
    pub tension: f64,
    pub half: f64,
    /// Half the rigid shoe's length under the wheel.
    pub shoe: f64,
}

impl Span {
    /// Bekker's pressure at sinkage `z`, nothing above the surface.
    pub(super) fn pressure(&self, z: f64) -> f64 {
        if z > 0.0 { self.modulus * libm::pow(z, self.law.n) } else { 0.0 }
    }

    /// The free span's length, from the middle to the shoe's end.
    pub(super) fn free(&self) -> f64 {
        (self.half - self.shoe).max(0.0)
    }

    /// The belt's sinkage at each of the `STEPS + 1` points from the middle (first) to the shoe's end (last), its
    /// middle sunk `middle`.
    pub(super) fn belt(&self, middle: f64, out: &mut Vec<f64>) {
        out.clear();
        let h = self.free() / f64::from(STEPS);
        let curve = |z: f64| self.width * self.pressure(z) / self.tension;
        // Stepping towards the wheel, `x` falls: with `t = −x`, dz/dt = −z', dz'/dt = −z''.
        let (mut z, mut s) = (middle, 0.0);
        out.push(z);
        for _ in 0..STEPS {
            let (k1z, k1s) = (-s, -curve(z));
            let (k2z, k2s) = (-(s + h / 2.0 * k1s), -curve(z + h / 2.0 * k1z));
            let (k3z, k3s) = (-(s + h / 2.0 * k2s), -curve(z + h / 2.0 * k2z));
            let (k4z, k4s) = (-(s + h * k3s), -curve(z + h * k3z));
            z += h / 6.0 * (k1z + 2.0 * k2z + 2.0 * k3z + k4z);
            s += h / 6.0 * (k1s + 2.0 * k2s + 2.0 * k3s + k4s);
            out.push(z);
        }
    }

    /// The middle's sinkage at which the belt meets the shoe of a wheel sunk `wheel`.
    pub(super) fn middle(&self, wheel: f64, scratch: &mut Vec<f64>) -> f64 {
        illinois(-wheel.abs(), wheel.abs(), |m| {
            self.belt(m, scratch);
            scratch.last().copied().unwrap_or(m) - wheel
        })
    }
}

/// The root of a function rising through zero on `[lo, hi]`, by the Illinois variant of the false position
/// (Dowell & Jarratt, *BIT* 11, 1971): bracketing, so it always converges, and superlinear.
pub(super) fn illinois(lo: f64, hi: f64, mut f: impl FnMut(f64) -> f64) -> f64 {
    let (mut a, mut b) = (lo, hi);
    let (mut fa, mut fb) = (f(a), f(b));
    if fa >= 0.0 {
        return a;
    }
    if fb <= 0.0 {
        return b;
    }
    let mut side = 0_i8;
    for _ in 0..100 {
        let c = (a * fb - b * fa) / (fb - fa);
        let fc = f(c);
        if fc.is_nan() || (b - a).abs() <= 1e-14 * (1.0 + c.abs()) || fc == 0.0 {
            return c;
        }
        if fc < 0.0 {
            a = c;
            fa = fc;
            if side == -1 {
                fb /= 2.0;
            }
            side = -1;
        } else {
            b = c;
            fb = fc;
            if side == 1 {
                fa /= 2.0;
            }
            side = 1;
        }
    }
    (a * fb - b * fa) / (fb - fa)
}
