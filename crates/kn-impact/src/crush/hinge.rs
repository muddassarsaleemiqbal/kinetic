//! A box tube struck off its axis folds sideways at one place instead of along itself: D. Kecman's bending collapse
//! (*Bending collapse of rectangular and square section tubes*, Int. J. Mech. Sci. 25(9–10), 1983; its formulas as printed
//! in *On the collapse mechanics of steel rectangular tubes in cantilever bending*, open access). The most it bears goes by
//! its flange, of width `a` over webs `b` deep: `σ_cr = (5.23 + 0.16 a/b) π² E / 12 (1 − ν²) (t/a)²` under the metal's
//! flow stress and it buckles first, over twice that and the section goes fully plastic, between the two in a straight
//! line. Bent on by `θ`, it bears what its eight fold lines take, `dW/dθ`, some standing and some rolling along its walls:
//! half of it after twenty degrees and a third after thirty, which is why a rail that bends saves so little of a crash.

use core::f64::consts::{FRAC_PI_2, PI};

use kn_math::det;
use kn_units::{NewtonMeters, Pascals, Radians};

use super::Tube;

/// The turn its energy's slope is taken over, rad.
const STEP: f64 = 1e-3;
/// How far it is folded where its flange meets itself, rad (Kecman's `θ_J` is about this for a square one).
const SHUT: f64 = 0.6;

impl Tube {
    /// Its most bending moment at flow stress `flow` in a metal of Young's modulus `modulus`, bent about its `a` sides.
    #[must_use]
    pub fn most_moment(&self, flow: Pascals, modulus: Pascals) -> NewtonMeters {
        let s = flow.value();
        let (a, b, t) = match *self {
            Self::Box { a, b, wall } => (a.value(), b.value(), wall.value()),
            // A round tube ovals and goes fully plastic: `D² t σ₀`.
            Self::Round { diameter, wall } => {
                return NewtonMeters::new(diameter.value() * diameter.value() * wall.value() * s);
            }
        };
        let plate = PI * PI * modulus.value() / (12.0 * (1.0 - 0.3 * 0.3));
        let ratio = (5.23 + 0.16 * a / b) * plate * (t / a) * (t / a) / s;
        let elastic = b * t * (3.0 * a + b) * s / 3.0;
        let inner = b - 2.0 * t;
        let plastic = s * t * (a * (b - t) + 0.5 * inner * inner);
        NewtonMeters::new(if ratio <= 1.0 {
            let wide = a * (0.7 * ratio + 0.3);
            b * t * s * ((3.0 * a + 2.0 * b) * wide + b * (2.0 * a + b)) / (3.0 * (a + b))
        } else if ratio < 2.0 {
            elastic + (plastic - elastic) * (ratio - 1.0)
        } else {
            plastic
        })
    }

    /// The moment it bears bent on by `turn`: no more than its most.
    #[must_use]
    pub fn folded_moment(&self, flow: Pascals, modulus: Pascals, turn: Radians) -> NewtonMeters {
        let most = self.most_moment(flow, modulus);
        let Self::Box { a, b, wall } = *self else { return most };
        let t = wall.value();
        let line = 0.25 * flow.value() * t * t;
        let turn = det::clamp(turn.value(), STEP, SHUT);
        let taken = |at: f64| line * folds([a.value(), b.value()], at);
        NewtonMeters::new(det::min((taken(turn + STEP) - taken(turn - STEP)) / (2.0 * STEP), most.value()))
    }
}

/// The work its fold lines have taken at a turn `theta`, m, over each line's moment a metre.
fn folds([a, b]: [f64; 2], theta: f64) -> f64 {
    let h = 0.5 * det::min(a, b);
    let rho = 0.5 * theta;
    let (sin, cos) = (libm::sin(rho), libm::cos(rho));
    let down = h - b * sin;
    let up = libm::asin(det::clamp(down / h, -1.0, 1.0));
    let y = b * cos - det::sqrt(det::max(h * h - down * down, 0.0));
    // The original's `z_A = b / 2 − y² / 2b`.
    let z = 0.5 * (b - y * y / b);
    let r = (0.07 - rho / 35.0) * h;
    let alpha = FRAC_PI_2 - rho - up;
    let psi = PI - 2.0 * up;
    // How far the web's fold turns, from flat: printed with its denominator's sign the other way about, which would have the
    // line give work back.
    let phi = libm::atan2(h * z, y * down - h * h * cos);
    let standing = 2.0 * a * alpha + a * psi + 2.0 * z * psi + 4.0 * b * phi;
    let rolling = 4.0 * h * z / r + 8.0 * z / (3.0 * r) * det::sqrt(h * h + y * y + z * z);
    standing + rolling + 2.0 * (a * rho + 2.0 * h * libm::atan2(z, y))
}
