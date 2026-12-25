//! The tyre pressed into soil. Its ground pressure is the inflation's and the carcass's, `p_g = p_gauge + p_carcass`
//! (`p_carcass = K_c δ_nom / A_nom`). Bekker's rigid wheel sinks until the soil under its bottom carries that much:
//!
//! - **Rigid mode** (the soil at the rigid wheel's sinkage carries no more than `p_g`): the tyre stays round, and its
//!   load is the soil's pressure over the circular entry arc in Bekker's closed form (Wong 2008, eq. 2.54),
//!   `W = b k √D z₀^(n+½) (3 − n) / 3`, the same as the rigid wheel's in `kn-couple-terrain` (§175).
//! - **Elastic mode** (the soil would carry more): the tyre flattens at `z₀ = z(p_g)` into a chord `2 x_f` at `p_g`,
//!   with the front arc ahead of it, `W = b (2 x_f p_g + ∫ p(z(x)) dx)`, and deflects as much as that load asks.
//!
//! The elastic load balance is solved by bisection on the deflection with Simpson's rule over the front arc, so no
//! Bekker tangent is ever taken (`tyres.md` §5.2 item 0). The rear half of the rigid wheel's arc carries nothing: soil hardly
//! springs back (1 to 2 mm in sand and snow, `docs/decisions.md` §778).
//!
//! **Memory** (Holm 1969): ground already pressed to `z_u` at `p_u` yields again at `0.885 p_u`, so it holds without
//! further work down to `z_y = z(0.885 p_u)`, and compaction resistance pays only below it.

use kn_terrain_contact::{BekkerLocal, reloaded_preconsolidation};
use kn_terrain_soil::Bekker;
use kn_units::{Meters, Newtons, Pascals};

/// Simpson intervals over the contour.
const INTERVALS: u32 = 32;
/// Bisection halvings.
const HALVINGS: u32 = 60;

/// How the tyre meets the soil.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Round: the soil is softer than the tyre.
    Rigid,
    /// Flattened: the tyre is softer than the soil.
    Elastic,
}

/// A tyre on soft ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SoftTyre {
    /// Its free radius `r₀`.
    pub free: Meters,
    /// Its tread's width `b`.
    pub tread: Meters,
    /// Its ground pressure `p_g`.
    pub ground: Pascals,
}

impl SoftTyre {
    /// A tyre whose ground pressure is `gauge` plus its carcass's `K_c δ_nom / A_nom`, with carcass stiffness
    /// `carcass` (N/m), nominal deflection `deflection` and nominal patch area `area` (m²).
    #[must_use]
    pub fn of(free: Meters, tread: Meters, gauge: Pascals, (carcass, deflection, area): (f64, Meters, f64)) -> Self {
        let pc = if area > 0.0 { carcass.max(0.0) * deflection.value().max(0.0) / area } else { 0.0 };
        Self { free, tread, ground: Pascals::new(gauge.value().max(0.0) + pc) }
    }
}

/// How deep and how the tyre sits.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sunk {
    /// Rigid or elastic.
    pub mode: Mode,
    /// Its sinkage `z₀` below the undisturbed surface.
    pub sinkage: Meters,
    /// Its own flattening `δ` (zero in rigid mode).
    pub deflection: Meters,
    /// Where the contact begins ahead of the axle, `x_e`.
    pub entry: Meters,
    /// The flat's half-length `x_f` (zero in rigid mode).
    pub flat: Meters,
    /// The highest pressure it puts on the soil.
    pub peak: Pascals,
}

/// The depth the ground holds without work: Holm's re-yield depth under the rut's memory, zero on virgin ground.
#[must_use]
pub fn memory(local: &BekkerLocal, tread: Meters) -> Meters {
    if local.deepest.value() <= 0.0 {
        return Meters::new(0.0);
    }
    let z = local.law.sinkage(tread, reloaded_preconsolidation(local.preconsolidation));
    Meters::new(z.value().min(local.deepest.value()))
}

/// The compaction resistance of a tread `tread` wide sunk to `sinkage` in ground that holds to `held` without work:
/// `b k (z₀^(n+1) − z_y^(n+1)) / (n + 1)` (Wong 2008, eq. 2.49).
#[must_use]
pub fn compaction(law: &Bekker, tread: Meters, sinkage: Meters, held: Meters) -> Newtons {
    let (z0, zy) = (sinkage.value().max(0.0), held.value().max(0.0));
    if z0 <= zy {
        return Newtons::new(0.0);
    }
    let n1 = law.n + 1.0;
    let k = law.modulus(tread);
    Newtons::new(tread.value() * k * (libm::pow(z0, n1) - libm::pow(zy, n1)) / n1)
}

/// The load the front arc carries from `from` to `to` ahead of the axle, where the contour stands `z(x)` deep.
fn arc(law: &Bekker, b: Meters, (from, to): (f64, f64), z: impl Fn(f64) -> f64) -> f64 {
    if to <= from {
        return 0.0;
    }
    let h = (to - from) / f64::from(INTERVALS);
    let p = |x: f64| law.pressure(b, Meters::new(z(x))).value();
    let mut sum = p(from) + p(to);
    for i in 1..INTERVALS {
        sum += if i % 2 == 1 { 4.0 } else { 2.0 } * p(from + h * f64::from(i));
    }
    b.value() * sum * h / 3.0
}

/// The highest root of `f(x) = 0` on `[lo, hi]` for `f` rising, by bisection.
fn bisect(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    for _ in 0..HALVINGS {
        let mid = 0.5 * (lo + hi);
        if f(mid) < 0.0 { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

impl SoftTyre {
    /// How it sits under `load` in soil `law`, no deeper than `floor`, and how deep, with the pressure under its middle where it is rigid.
    fn stands(&self, law: &Bekker, load: Newtons, floor: Meters) -> (Mode, f64, Pascals) {
        let (r, b, w) = (self.free.value().max(1e-6), self.tread, load.value().max(0.0));
        let deepest = floor.value().clamp(0.0, r);
        let n = law.n;
        let bk = b.value() * law.modulus(b);
        let rigid = if bk > 0.0 && n > 0.0 {
            libm::pow(3.0 * w / ((3.0 - n) * bk * libm::sqrt(2.0 * r)), 2.0 / (2.0 * n + 1.0))
        } else {
            deepest
        };
        let z_rigid = rigid.min(deepest);
        let soil = law.pressure(b, Meters::new(z_rigid));
        if soil <= self.ground || w <= 0.0 {
            return (Mode::Rigid, z_rigid, soil);
        }
        (Mode::Elastic, law.sinkage(b, self.ground).value().min(deepest), self.ground)
    }

    /// How deep the tyre stands under `load` in soil `law`, no deeper than `floor` (the bedrock's clearance): [`Self::sink`]'s sinkage alone, which its
    /// deflection has no part in.
    #[must_use]
    pub fn sinkage(&self, law: &Bekker, load: Newtons, floor: Meters) -> Meters {
        Meters::new(self.stands(law, load, floor).1)
    }

    /// How the tyre sits under `load` in soil `law`, no deeper than `floor` (the bedrock's clearance).
    #[must_use]
    pub fn sink(&self, law: &Bekker, load: Newtons, floor: Meters) -> Sunk {
        let (r, b, w) = (self.free.value().max(1e-6), self.tread, load.value().max(0.0));
        let pg = self.ground.value();
        let (mode, z0, peak) = self.stands(law, load, floor);
        if mode == Mode::Rigid {
            let xe = libm::sqrt((2.0 * r * z0 - z0 * z0).max(0.0));
            return Sunk {
                mode,
                sinkage: Meters::new(z0),
                deflection: Meters::new(0.0),
                entry: Meters::new(xe),
                flat: Meters::new(0.0),
                peak,
            };
        }
        // The flat at z₀ with the centre r₀ − δ above it: its half-length, and the arc ahead to the surface.
        let geometry = |d: f64| {
            let c = r - d;
            let xf = libm::sqrt((r * r - c * c).max(0.0));
            let xe = if c > z0 { libm::sqrt((r * r - (c - z0) * (c - z0)).max(0.0)) } else { r };
            (c, xf, xe.max(xf))
        };
        let elastic_load = |d: f64| {
            let (c, xf, xe) = geometry(d);
            let front = arc(law, b, (xf, xe), |x| (z0 - (c - libm::sqrt((r * r - x * x).max(0.0)))).max(0.0));
            b.value() * 2.0 * xf * pg + front
        };
        let d = bisect(0.0, r, |d| elastic_load(d) - w);
        let (_, xf, xe) = geometry(d);
        Sunk {
            mode,
            sinkage: Meters::new(z0),
            deflection: Meters::new(d),
            entry: Meters::new(xe),
            flat: Meters::new(xf),
            peak,
        }
    }
}
