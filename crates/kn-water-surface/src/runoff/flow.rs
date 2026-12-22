//! The flow through a face between two cells: the shallow-water equations' HLL flux (Harten, Lax & van Leer 1983; the
//! dry front's speeds as Toro, *Shock-Capturing Methods for Free-Surface Shallow Flows*, Wiley, 2001, §10.8) between
//! states reconstructed over the step in the bed by Chen & Noelle (*SIAM Journal on Numerical Analysis* 55, 2017,
//! equations 2.15 to 2.18).
//!
//! The reconstruction keeps still water still over any bed, never draws a depth below zero, and drives water thinner
//! than the bed's own step (a film down a cut face) by the whole drop, where the older reconstruction of Audusse et
//! al. (2004) drives it by the film's depth alone. The design first took the local-inertial equations with the Froude
//! number held to 1; these hold supercritical flow too, which is what runs down a cut face.

use libm::sqrt;

/// Standard gravity, m/s².
pub(super) const G: f64 = 9.806_65;

/// The water on one side of a face: its depth, m, its velocity through the face and along it, m/s, and its bed, m.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Side {
    pub(super) h: f64,
    pub(super) u: f64,
    pub(super) v: f64,
    pub(super) z: f64,
}

/// What passes a face a second and a metre of it: the water, m²/s, its momentum along the face, m³/s², and the momentum
/// across it each side gives up, m³/s², the bed's step taken into it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Flux {
    pub(super) water: f64,
    pub(super) along: f64,
    pub(super) near: f64,
    pub(super) far: f64,
}

/// The flux from `l` to `r`.
pub(super) fn through(l: Side, r: Side) -> Flux {
    let (wl, wr) = (l.z + l.h, r.z + r.h);
    let step = l.z.max(r.z).min(wl.min(wr));
    let (hl, hr) = ((wl - step).min(l.h).max(0.0), (wr - step).min(r.h).max(0.0));
    let (water, across) = hll((hl, l.u), (hr, r.u));
    let bed = |h: f64, h_face: f64, rise: f64| 0.5 * G * (h + h_face) * rise;
    Flux {
        water,
        along: water * if water >= 0.0 { l.v } else { r.v },
        near: across + bed(l.h, hl, step - l.z),
        far: across + bed(r.h, hr, step - r.z),
    }
}

/// The HLL flux of water and of its momentum between two depths and velocities.
fn hll((hl, ul): (f64, f64), (hr, ur): (f64, f64)) -> (f64, f64) {
    if hl <= 0.0 && hr <= 0.0 {
        return (0.0, 0.0);
    }
    let (cl, cr) = (sqrt(G * hl), sqrt(G * hr));
    let (slow, fast) = if hr <= 0.0 {
        (ul - cl, ul + 2.0 * cl)
    } else if hl <= 0.0 {
        (ur - 2.0 * cr, ur + cr)
    } else {
        ((ul - cl).min(ur - cr), (ul + cl).max(ur + cr))
    };
    let (ql, qr) = (hl * ul, hr * ur);
    let (ml, mr) = (ql * ul + 0.5 * G * hl * hl, qr * ur + 0.5 * G * hr * hr);
    if slow >= 0.0 {
        return (ql, ml);
    }
    if fast <= 0.0 {
        return (qr, mr);
    }
    let span = fast - slow;
    ((fast * ql - slow * qr + slow * fast * (hr - hl)) / span, (fast * ml - slow * mr + slow * fast * (qr - ql)) / span)
}

/// The smaller of two slopes where they agree in sign, none where they do not.
pub(super) fn minmod(a: f64, b: f64) -> f64 {
    if a * b <= 0.0 {
        0.0
    } else if a.abs() < b.abs() {
        a
    } else {
        b
    }
}

/// The velocity left of `u` after `dt` of Manning friction with roughness `n` under depth `h`: the implicit
/// `u' (1 + dt g n² |u| / h^(4/3)) = u` with `|u|` the new speed's, a quadratic, so that a steady flow stands at
/// Manning's normal depth whatever the step. `(u, v)` keeps its direction.
pub(super) fn rubbed((u, v): (f64, f64), h: f64, n: f64, dt: f64) -> (f64, f64) {
    let speed = sqrt(u * u + v * v);
    if speed <= 0.0 || n <= 0.0 {
        return (u, v);
    }
    let k = dt * G * n * n / (h * libm::cbrt(h));
    let left = 2.0 / (1.0 + sqrt(1.0 + 4.0 * k * speed));
    (u * left, v * left)
}
