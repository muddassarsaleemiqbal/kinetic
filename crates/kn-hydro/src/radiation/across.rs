//! The waves a section makes as it sways and rolls (§4.1), in deep water.
//!
//! On the circle of its Lewis form `z = M (ζ + a₁/ζ + a₃/ζ³)`, the water below, the flow is one horizontal dipole in the
//! middle of the waterline, which makes the waves, and potentials that make none (F. Ursell, "On the heaving motion of a
//! circular cylinder on the surface of a fluid", *Q. J. Mechanics and Applied Mathematics* 2, 1949; F. Tasai, "Hydrodynamic
//! force and moment produced by swaying and rolling oscillation of cylinders on the free surface", *Reports of Research
//! Institute for Applied Mechanics, Kyushu* 9, 1961). A potential `Re f` with
//!
//! `f = ζ^−n + i k M (ζ^−(n−1)/(n−1) − a₁ ζ^−(n+1)/(n+1) − 3 a₃ ζ^−(n+3)/(n+3))`, `n = 3, 5, …`,
//!
//! keeps the free surface's `∂φ/∂y = k φ`, for `df/dζ + i k z′ f` is real on it. Their strengths are those whose flow through
//! the hull is nearest the hull's own, by least squares over points of it.
//!
//! The dipole of strength `q` sends waves of potential `π k q` to each side, so what the motions `i` and `j` radiate is
//! `b_ij = ρ ω π² k² Re(q_i q_j*)`, the energy they carry away.

use core::f64::consts::{EULER_GAMMA, PI};

use kn_math::{Complex, det};

use crate::strip::{Section, lewis};

/// Points on the half of the hull that is worked out, and the potentials that make no wave.
const POINTS: u32 = 24;
const TERMS: u32 = 8;

/// A section's damping per unit length as it sways, as its roll about the middle of its waterline pushes it sideways, and as
/// it rolls (N·s/m², N·s/m, N·s), for `ρ = g = 1`. The roll is about the way ahead, as the sway is to starboard.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Across {
    pub sway: f64,
    pub both: f64,
    pub roll: f64,
}

/// `section`'s for waves of `k` rad/m.
pub(super) fn across(section: &Section, k: f64) -> Across {
    let (b, t) = (section.beam, section.draft);
    if b <= 0.0 || t <= 0.0 || k <= 0.0 {
        return Across::default();
    }
    let (a1, a3) = lewis(b / (2.0 * t), section.area / (b * t));
    let form = Form { size: t / (1.0 - a1 + a3), a1, a3 };
    let places: Vec<Place> =
        (0..POINTS).map(|p| form.at(-(f64::from(p) + 0.5) * PI / (2.0 * f64::from(POINTS)))).collect();
    // Each flow's rate through the hull there: the two motions', the dipole's two parts, and the waveless ones'.
    let row = |rate: &dyn Fn(&Place) -> f64| places.iter().map(|at| rate(at) * at.weight).collect::<Vec<f64>>();
    let through = |slope: Complex, at: &Place| (slope * at.normal).re;
    let mut motions = [row(&|at| at.normal.re), row(&|at| at.z.im * at.normal.re - at.z.re * at.normal.im)];
    let mut dipole =
        [row(&|at| through(standing(at.z, k), at)), row(&|at| through(wave(at.z, k).scale(PI * k * k), at))];
    let mut others: Vec<Vec<f64>> =
        (0..TERMS).map(|m| f64::from(2 * m + 3)).map(|n| row(&|at| through(form.waveless(n, at, k), at))).collect();
    // The waveless ones take what they can of all the rest: what is left is square to them.
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let less = |a: &mut [f64], b: &[f64], by: f64| a.iter_mut().zip(b).for_each(|(x, y)| *x -= by * y);
    while let Some(row) = others.pop() {
        let size = dot(&row, &row);
        if size > 0.0 {
            for rest in others.iter_mut().chain(&mut motions).chain(&mut dipole) {
                let by = dot(rest, &row) / size;
                less(rest, &row, by);
            }
        }
    }
    let [near, far] = &dipole;
    let size = dot(near, near) + dot(far, far);
    if size <= 0.0 {
        return Across::default();
    }
    let [sway, roll] = motions.each_ref().map(|m| Complex::new(dot(near, m) / size, -dot(far, m) / size));
    let flux = |a: Complex, b: Complex| det::sqrt(k) * PI * PI * k * k * (a * b.conj()).re;
    Across { sway: flux(sway, sway), both: flux(sway, roll), roll: flux(roll, roll) }
}

/// A Lewis form.
struct Form {
    size: f64,
    a1: f64,
    a3: f64,
}

/// A place on a hull: on the form's circle, in the water, how fast the one goes with the other, the way out of the hull, and the root of
/// the length it stands for.
struct Place {
    zeta: Complex,
    z: Complex,
    rate: Complex,
    normal: Complex,
    weight: f64,
}

impl Form {
    /// The place `angle` round the circle, less than nothing under water.
    fn at(&self, angle: f64) -> Place {
        let turn = |n: f64| Complex::polar(1.0, n * angle);
        let zeta = turn(1.0);
        let z = (zeta + turn(-1.0).scale(self.a1) + turn(-3.0).scale(self.a3)).scale(self.size);
        let rate = (Complex::ONE - turn(-2.0).scale(self.a1) - turn(-4.0).scale(3.0 * self.a3)).scale(self.size);
        let out = rate * zeta;
        let long = out.abs().max(f64::MIN_POSITIVE);
        Place { zeta, z, rate, normal: out.scale(1.0 / long), weight: det::sqrt(long) }
    }

    /// `df/dz` of the waveless potential `n` at `at`.
    fn waveless(&self, n: f64, at: &Place, k: f64) -> Complex {
        let power = |m: f64| Complex::polar(1.0, -m * at.zeta.arg());
        let surface = power(n + 4.0).scale(3.0 * self.a3) + power(n + 2.0).scale(self.a1) - power(n);
        (power(n + 1.0).scale(-n) + (Complex::J * surface).scale(k * self.size)) / at.rate
    }
}

/// `e^{−ikz}`: a wave of `k` rad/m.
fn wave(z: Complex, k: f64) -> Complex {
    Complex::polar(det::exp(k * z.im), -k * z.re)
}

/// `df/dz` at `z` of a unit horizontal dipole at the origin under a free surface, the part that stands with its strength:
/// of `f = −i ∫ κ e^{−iκz} / (κ − k) dκ`, whose principal value is an exponential integral. A quarter period behind it goes `π k²` of
/// the [`wave`], which sends its waves outward.
fn standing(z: Complex, k: f64) -> Complex {
    let j = Complex::J;
    let near = wave(z, k) * (integral((-j * z).scale(k)) - j.scale(PI));
    let once = Complex::ONE / (j * z) + near.scale(k);
    Complex::ONE / (z * z) - once.scale(k)
}

/// The exponential integral `E₁(s)`, off its cut along the negative reals: its series near the origin, its continued fraction
/// further out (Abramowitz and Stegun, *Handbook of Mathematical Functions*, 5.1.11 and 5.1.22).
fn integral(s: Complex) -> Complex {
    if s.abs() < 20.0 {
        let mut sum = -Complex::new(EULER_GAMMA + det::ln(s.abs()), s.arg());
        let mut term = Complex::ONE;
        for n in 1..90_u32 {
            let n = f64::from(n);
            term = -(term * s).scale(1.0 / n);
            sum -= term.scale(1.0 / n);
        }
        return sum;
    }
    let mut tail = Complex::ZERO;
    for n in (1..60_u32).rev() {
        let n = Complex::real(f64::from(n));
        tail = n / (Complex::ONE + n / (s + tail));
    }
    Complex::polar(det::exp(-s.re), -s.im) / (s + tail)
}
