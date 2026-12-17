//! Reference curves the tests check against, kept apart from the model.
//!
//! **Bakker, Nyborg and Pacejka (1987)**, "Tyre modelling for use in vehicle dynamics studies", SAE 870421: the
//! Magic Formula's passenger-car example, the coefficients as widely reprinted (load in kN, slip angle in degrees, slip
//! in per cent, force in N, moment in N·m). The paper itself was not reachable here; the design notes the same
//! (`tyres.md` §7), so a figure from it gates within the case's 8 % and no closer.

/// `D sin(C atan(B x − E (B x − atan(B x))))`.
fn magic(b: f64, c: f64, d: f64, e: f64, x: f64) -> f64 {
    let bx = b * x;
    d * libm::sin(c * libm::atan(bx - e * (bx - libm::atan(bx))))
}

/// Bakker 1987's lateral force (N, positive for a positive slip angle) at load `fz` kN and slip angle `deg` degrees.
pub(crate) fn bakker_fy(fz: f64, deg: f64) -> f64 {
    let c = 1.30;
    let d = -22.1 * fz * fz + 1011.0 * fz;
    let bcd = 1078.0 * libm::sin(1.82 * libm::atan(0.208 * fz));
    let e = -0.354 * fz + 0.707;
    magic(bcd / (c * d), c, d, e, deg)
}

/// Bakker 1987's longitudinal force (N) at load `fz` kN and slip `pct` per cent.
pub(crate) fn bakker_fx(fz: f64, pct: f64) -> f64 {
    let c = 1.65;
    let d = -21.3 * fz * fz + 1144.0 * fz;
    let bcd = (49.6 * fz * fz + 226.0 * fz) * libm::exp(-0.069 * fz);
    let e = -0.006 * fz * fz + 0.056 * fz + 0.486;
    magic(bcd / (c * d), c, d, e, pct)
}

/// Bakker 1987's cornering stiffness (N per radian) at load `fz` kN.
pub(crate) fn bakker_c_alpha(fz: f64) -> f64 {
    1078.0 * libm::sin(1.82 * libm::atan(0.208 * fz)) * 180.0 / core::f64::consts::PI
}

/// Bakker 1987's peak lateral friction `D / F_z` at load `fz` kN.
pub(crate) fn bakker_mu_y(fz: f64) -> f64 {
    (-22.1 * fz * fz + 1011.0 * fz) / (1000.0 * fz)
}

/// Bakker 1987's initial pneumatic trail (m) at load `fz` kN: `−M_z / F_y` as `α → 0`, the ratio of the two
/// curves' `BCD`.
pub(crate) fn bakker_trail(fz: f64) -> f64 {
    let bcd_z = (-1.86 * fz * fz - 2.73 * fz) * libm::exp(-0.110 * fz);
    let bcd_y = 1078.0 * libm::sin(1.82 * libm::atan(0.208 * fz));
    -bcd_z / bcd_y
}

/// Composite Simpson's rule over `[lo, hi]` with `n` (even) intervals.
pub(crate) fn simpson(f: impl Fn(f64) -> f64, lo: f64, hi: f64, n: u32) -> f64 {
    let h = (hi - lo) / f64::from(n);
    let mut sum = f(lo) + f(hi);
    for i in 1..n {
        let w = if i % 2 == 1 { 4.0 } else { 2.0 };
        sum += w * f(lo + h * f64::from(i));
    }
    sum * h / 3.0
}
