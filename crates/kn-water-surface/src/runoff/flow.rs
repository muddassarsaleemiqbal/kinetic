//! The flow through a face between two cells: the shallow-water equations' HLL flux (Harten, Lax & van Leer 1983; the
//! dry front's speeds as Toro, *Shock-Capturing Methods for Free-Surface Shallow Flows*, Wiley, 2001, §10.8) between
//! states reconstructed over the step in the bed by Chen & Noelle (*SIAM Journal on Numerical Analysis* 55, 2017,
//! equations 2.15 to 2.18).
//!
//! The reconstruction keeps still water still over any bed, never draws a depth below zero, and drives water thinner
//! than the bed's own step (a film down a cut face) by the whole drop, where the older reconstruction of Audusse et
//! al. (2004) drives it by the film's depth alone. The design first took the local-inertial equations with the Froude
//! number held to 1; these hold supercritical flow too, which is what runs down a cut face.
//!
//! Everything here takes four faces or cells at a time, and works out every case of each and then picks.

use wide::f64x4;

use super::wide::cbrt;

/// Standard gravity, m/s².
pub(super) const G: f64 = 9.806_65;

/// Half of gravity, which pressure goes by.
const HALF_G: f64x4 = f64x4::new([0.5 * G; 4]);
const ZERO: f64x4 = f64x4::ZERO;

/// The water on one side of a face: its depth, m, its velocity through the face and along it, m/s, and its bed, m.
#[derive(Clone, Copy, Debug)]
pub(super) struct Side {
    pub(super) h: f64x4,
    pub(super) u: f64x4,
    pub(super) v: f64x4,
    pub(super) z: f64x4,
}

impl Side {
    /// `yes` where `which` is set, this elsewhere.
    #[inline]
    pub(super) fn or(self, which: f64x4, yes: Self) -> Self {
        let pick = |yes: f64x4, no: f64x4| which.select(yes, no);
        Self { h: pick(yes.h, self.h), u: pick(yes.u, self.u), v: pick(yes.v, self.v), z: pick(yes.z, self.z) }
    }
}

/// What passes a face a second and a metre of it: the water, m²/s, its momentum along the face, m³/s², and the momentum
/// across it each side gives up, m³/s², the bed's step taken into it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Flux {
    pub(super) water: f64x4,
    pub(super) along: f64x4,
    pub(super) near: f64x4,
    pub(super) far: f64x4,
}

impl Flux {
    /// Nothing.
    pub(super) const NONE: Self = Self { water: ZERO, along: ZERO, near: ZERO, far: ZERO };

    /// The mean of this and `other`.
    #[inline]
    pub(super) fn mean(self, other: Self) -> Self {
        let mean = |a: f64x4, b: f64x4| f64x4::splat(0.5) * (a + b);
        Self {
            water: mean(self.water, other.water),
            along: mean(self.along, other.along),
            near: mean(self.near, other.near),
            far: mean(self.far, other.far),
        }
    }
}

/// The flux from `l` to `r`.
#[inline]
pub(super) fn through(l: Side, r: Side) -> Flux {
    let (wl, wr) = (l.z + l.h, r.z + r.h);
    let step = l.z.fast_max(r.z).fast_min(wl.fast_min(wr));
    let hl = (wl - step).fast_min(l.h).fast_max(ZERO);
    let hr = (wr - step).fast_min(r.h).fast_max(ZERO);
    let (water, across) = hll((hl, l.u), (hr, r.u));
    let bed = |h: f64x4, h_face: f64x4, rise: f64x4| HALF_G * (h + h_face) * rise;
    Flux {
        water,
        along: water * water.simd_ge(ZERO).select(l.v, r.v),
        near: across + bed(l.h, hl, step - l.z),
        far: across + bed(r.h, hr, step - r.z),
    }
}

/// The HLL flux of water and of its momentum between two depths and velocities.
#[inline]
fn hll((hl, ul): (f64x4, f64x4), (hr, ur): (f64x4, f64x4)) -> (f64x4, f64x4) {
    let g = f64x4::splat(G);
    let (cl, cr) = ((g * hl).sqrt(), (g * hr).sqrt());
    let (dry_l, dry_r) = (hl.simd_le(ZERO), hr.simd_le(ZERO));
    let two = f64x4::splat(2.0);
    let (back_l, back_r) = (ul - cl, ur - cr);
    let (on_l, on_r) = (ul + cl, ur + cr);
    let slow = dry_r.select(back_l, dry_l.select(ur - two * cr, back_l.fast_min(back_r)));
    let fast = dry_r.select(ul + two * cl, dry_l.select(on_r, on_l.fast_max(on_r)));
    let (ql, qr) = (hl * ul, hr * ur);
    let (ml, mr) = (ql * ul + HALF_G * hl * hl, qr * ur + HALF_G * hr * hr);
    let span = fast - slow;
    let both = slow * fast;
    let water = (fast * ql - slow * qr + both * (hr - hl)) / span;
    let across = (fast * ml - slow * mr + both * (qr - ql)) / span;
    let (all_l, all_r) = (slow.simd_ge(ZERO), fast.simd_le(ZERO));
    let pick = |l: f64x4, r: f64x4, mid: f64x4| !(dry_l & dry_r) & all_l.select(l, all_r.select(r, mid));
    (pick(ql, qr, water), pick(ml, mr, across))
}

/// The smaller of two slopes where they agree in sign, none where they do not.
#[inline]
pub(super) fn minmod(a: f64x4, b: f64x4) -> f64x4 {
    let apart = (a * b).simd_le(ZERO);
    !apart & a.abs().simd_lt(b.abs()).select(a, b)
}

/// The velocity left of `(u, v)` after a time under depth `h`, over THIN, of Manning friction: `drag` is the time by `g n²`.
/// The implicit `u' (1 + dt g n² |u| / h^(4/3)) = u` with `|u|` the new speed's is a quadratic, so that a steady flow stands
/// at Manning's normal depth whatever the step. `(u, v)` keeps its direction.
#[inline]
pub(super) fn rubbed((u, v): (f64x4, f64x4), h: f64x4, drag: f64) -> (f64x4, f64x4) {
    if drag <= 0.0 {
        return (u, v);
    }
    let speed = (u * u + v * v).sqrt();
    let k = f64x4::splat(drag) / (h * cbrt(h));
    let left = f64x4::splat(2.0) / (f64x4::ONE + (f64x4::ONE + f64x4::splat(4.0) * k * speed).sqrt());
    let still = speed.simd_le(ZERO);
    (still.select(u, u * left), still.select(v, v * left))
}
