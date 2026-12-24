//! Mud: the wet state of clay and loam (`terrain.md` §3.5, "Mud by moisture content"), anchored to Wong's Table 2.3
//! rows for one soil at two moistures: heavy clay (WES) at 25 % and 40 %, sandy loam at 15 % and 22 %
//! (Wong, *Theory of Ground Vehicles*, 4th ed., 2008). Their saturations are the design table's: 0.55 and 0.88 for
//! the clay, 0.35 and 0.65 for the loam.
//!
//! Between its two anchors a soil's sinkage exponent moves in a straight line with saturation and its moduli
//! geometrically (a straight line in their logarithms, since Wong's moduli fall by factors: the clay's `k_φ` 15 times,
//! the loam's 35), each taken as a change from the kind's reference state, so the reference state is kept exactly at
//! the lower anchor. Below the lower anchor a soil is as at its reference state; above the upper one, as at the
//! upper: nothing past the published rows is guessed. A kind without two published rows (sand, gravel, peat, silt,
//! snow, crushed rock) keeps its reference sinkage at every saturation until rows are cited (`docs/decisions.md`
//! §129). The design's single exponential `exp(−α_w (S_r − 0.55))` cannot meet both soils' rows (the clay's needs
//! `α_w = 8.2`, the loam's, with its rows either side of 0.55, 36), so it is replaced by the anchors themselves.

use std::sync::LazyLock;

use kn_units::{Pascals, Radians, floor_u64};

use crate::soil::{Reference, TABLE_2_3};
use crate::{Bekker, SoilKind};

/// One soil's two published moisture states and their saturations.
struct Anchors {
    dry: (&'static str, &'static str, f64),
    wet: (&'static str, &'static str, f64),
}

const CLAY: Anchors = Anchors { dry: ("Heavy clay", "25 %", 0.55), wet: ("Heavy clay", "40 %", 0.88) };
const LOAM: Anchors = Anchors { dry: ("Sandy loam", "15 %", 0.35), wet: ("Sandy loam", "22 %", 0.65) };

fn row(name: &str, moisture: &str) -> Option<&'static Reference> {
    TABLE_2_3.iter().find(|r| r.name == name && r.moisture == moisture)
}

/// `kind`'s dry and wet rows and how far `saturation` lies from the one to the other, 0 to 1.
fn rows(kind: SoilKind, saturation: f64) -> Option<(&'static Reference, &'static Reference, f64)> {
    let anchors = match kind {
        SoilKind::Clay => CLAY,
        SoilKind::Loam => LOAM,
        _ => return None,
    };
    let (dry, wet) = (row(anchors.dry.0, anchors.dry.1)?, row(anchors.wet.0, anchors.wet.1)?);
    let (s0, s1) = (anchors.dry.2, anchors.wet.2);
    let t = if saturation.is_finite() { ((saturation - s0) / (s1 - s0)).clamp(0.0, 1.0) } else { 0.0 };
    Some((dry, wet, t))
}

/// The cohesion and friction of `kind` at `saturation`: from a clay's or a loam's own at the lower of Wong's rows to the upper row's, whose
/// sinkage it has there too (heavy clay at 40 %, 20.69 kPa and 6°; sandy loam at 22 %, 1.38 kPa and 38°).
/// What cohesion sand and gravel have is the pull of the damp between their grains, and goes when they are full.
#[must_use]
pub fn wet_strength(kind: SoilKind, saturation: f64) -> (Pascals, Radians) {
    static STEPS: LazyLock<Steps<(Pascals, Radians)>> = LazyLock::new(|| steps(strength_at));
    known(&STEPS, kind, saturation).unwrap_or_else(|| strength_at(kind, saturation))
}

/// What some law gives for each kind of soil at each step of a cell's moisture byte: the ground's own moistures are these and no others, and a wheel or
/// a shoe asks for the same few some dozen times a step.
type Steps<T> = [[T; 256]; 8];

/// `law` at every step.
fn steps<T>(law: fn(SoilKind, f64) -> T) -> Steps<T> {
    let wet = |byte: usize| u8::try_from(byte).map_or(1.0, |byte| f64::from(byte) / 255.0);
    SoilKind::ALL.map(|kind| core::array::from_fn(|byte| law(kind, wet(byte))))
}

/// What `steps` has for `kind` at `saturation`, where that is just a step of the byte.
fn known<T: Copy>(steps: &Steps<T>, kind: SoilKind, saturation: f64) -> Option<T> {
    let byte = floor_u64(saturation * 255.0 + 0.5).and_then(|n| u8::try_from(n).ok())?;
    let row = steps.get(kind.index()).filter(|_| f64::from(byte) / 255.0 == saturation)?;
    row.get(usize::from(byte)).copied()
}

/// [`wet_strength`] worked out.
fn strength_at(kind: SoilKind, saturation: f64) -> (Pascals, Radians) {
    let own = kind.params();
    if matches!(kind, SoilKind::Sand | SoilKind::Gravel) && saturation >= 1.0 {
        return (Pascals::new(0.0), own.friction);
    }
    let Some((_, wet, t)) = rows(kind, saturation).filter(|r| r.2 > 0.0) else { return (own.cohesion, own.friction) };
    let cohesion = between(own.cohesion.value(), wet.cohesion.value(), t);
    let slope = between(libm::tan(own.friction.value()), libm::tan(wet.friction.value()), t);
    (Pascals::new(cohesion), Radians::new(libm::atan(slope)))
}

/// The geometric step from `a` to `b` a fraction `t` of the way; the straight one where either is not positive.
fn between(a: f64, b: f64, t: f64) -> f64 {
    if a > 0.0 && b > 0.0 { a * libm::pow(b / a, t) } else { a + (b - a) * t }
}

/// The saturations between which clay sticks to what presses it harder than to itself: drier it crumbles off, wetter it
/// flows (`tyres.md` §5.2, after Bekker 1969).
const STICKY: core::ops::RangeInclusive<f64> = 0.65..=0.85;

/// Whether `kind` at `saturation` sticks to a tread, a chain or a wheel and packs there.
#[must_use]
pub fn sticks(kind: SoilKind, saturation: f64) -> bool {
    kind == SoilKind::Clay && STICKY.contains(&saturation)
}

/// The sinkage law of `kind` at saturation `saturation` (`S_r`, 0 dry to 1 saturated).
#[must_use]
pub fn wetted(kind: SoilKind, saturation: f64) -> Bekker {
    static STEPS: LazyLock<Steps<Bekker>> = LazyLock::new(|| steps(sinkage_at));
    known(&STEPS, kind, saturation).unwrap_or_else(|| sinkage_at(kind, saturation))
}

/// [`wetted`] worked out.
fn sinkage_at(kind: SoilKind, saturation: f64) -> Bekker {
    let reference = kind.params().sinkage;
    let Some((dry, wet, t)) = rows(kind, saturation) else { return reference };
    let (dry, wet) = (dry.sinkage, wet.sinkage);
    let at = Bekker {
        n: dry.n + (wet.n - dry.n) * t,
        k_c: between(dry.k_c, wet.k_c, t),
        k_phi: between(dry.k_phi, wet.k_phi, t),
    };
    let ratio = |now: f64, base: f64, own: f64| if base != 0.0 { own * now / base } else { own };
    Bekker {
        n: reference.n + (at.n - dry.n),
        k_c: ratio(at.k_c, dry.k_c, reference.k_c),
        k_phi: ratio(at.k_phi, dry.k_phi, reference.k_phi),
    }
}
