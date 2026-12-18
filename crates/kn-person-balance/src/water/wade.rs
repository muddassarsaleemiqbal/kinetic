//! A wader in a current, the depth regimes, and floating.

use kn_math::det;
use kn_person_body::Layout;

use super::Piece;
use crate::lipm::G;

/// The body's density with the lungs inflated, kg/m³ (§3).
pub const BODY_DENSITY: f64 = 1010.0;
/// Fresh water's density, kg/m³ (§3).
pub const FRESH_WATER: f64 = 999.0;
/// Sea water's density, kg/m³ (§3).
pub const SEA_WATER: f64 = 1025.0;
/// A limb's drag coefficient across a flow: a circular cylinder's 1.0–1.2 (Hoerner 1965); the middle.
pub const DRAG_COEFFICIENT: f64 = 1.1;
/// A life jacket's buoyancy, N (EN ISO 12402-3: the 150 N class).
pub const LIFE_JACKET: f64 = 150.0;
/// The boots' friction on a wet river bed: estimate (`docs/decisions.md` §343).
const BED_FRICTION: f64 = 0.5;

/// What a current does to a person standing in it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wading {
    /// The water's lift on the body, N.
    pub buoyancy: f64,
    /// What the feet still carry, N: the weight less the buoyancy.
    pub normal: f64,
    /// The current's drag, N.
    pub drag: f64,
    /// The height the drag acts at, over the feet, m.
    pub drag_height: f64,
    /// The friction the bed can give, N.
    pub grip: f64,
    /// Whether the current slides or topples the person: the drag past the grip, or its moment about the
    /// downstream edge of the sole past the weight's.
    pub swept: bool,
}

impl Wading {
    /// `layout` standing upright in water `depth` deep, of density `density`, flowing at `speed`, leaning upstream as
    /// far as the sole lets them.
    #[must_use]
    pub fn standing(layout: &Layout, depth: f64, speed: f64, density: f64) -> Self {
        let pieces = layout.segments.map(|s| Piece::standing(&s, BODY_DENSITY));
        let (mut buoyancy, mut area, mut moment) = (0.0, 0.0, 0.0);
        for p in &pieces {
            buoyancy += density * p.volume * p.submerged(depth) * G;
            let a = p.frontal_area(depth);
            let lo = det::min(p.a.y, p.b.y) - p.radius;
            area += a;
            let wet = det::max(det::min(depth, det::max(p.a.y, p.b.y) + p.radius) - lo, 0.0);
            moment += a * (lo + 0.5 * wet);
        }
        let weight = layout.mass().value() * G;
        let normal = det::max(weight - buoyancy, 0.0);
        let drag = 0.5 * density * DRAG_COEFFICIENT * area * speed * speed;
        let drag_height = if area > 0.0 { moment / area } else { 0.0 };
        let grip = BED_FRICTION * normal;
        // Leaning upstream, the weight's line can stand at the sole's upstream end: the sole's length is its lever.
        let lever = layout.sole().0.value();
        let swept = normal <= 0.0 || drag > grip || drag * drag_height > normal * lever;
        Self { buoyancy, normal, drag, drag_height, grip, swept }
    }
}

/// Where a person is in the water.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Regime {
    /// Below the ankles: walking as on land.
    Dry,
    /// Ankle to knee: walking, with the legs' drag.
    Shallow,
    /// Thigh to chest: wading, the feet lightened by the buoyancy.
    Wading,
    /// Off their feet: swimming or treading water.
    Swimming,
}

/// The reference stature the regimes' depths are given at, m.
const REFERENCE_STATURE: f64 = 1.755;

/// The regime at water `depth` for a person of `stature`, coming from `previous`, `swept` or not: ankle depth
/// 0.10 m, knee 0.50 m, chest 1.25 m, and swimming from 1.35 m (§3, scaled with stature). Between 1.25 and 1.35 m the
/// regime holds, so a wader bobbing at the chest does not flicker.
#[must_use]
pub fn regime(depth: f64, stature: f64, previous: Regime, swept: bool) -> Regime {
    let k = stature / REFERENCE_STATURE;
    if swept || depth > 1.35 * k {
        Regime::Swimming
    } else if depth > 1.25 * k {
        if previous == Regime::Swimming { Regime::Swimming } else { Regime::Wading }
    } else if depth > 0.50 * k {
        Regime::Wading
    } else if depth > 0.10 * k {
        Regime::Shallow
    } else {
        Regime::Dry
    }
}

/// The water level, over the feet, at which `layout` floats upright in water of `density` with `lift` N of added
/// buoyancy (a life jacket on the chest), or `None` if it sinks. Found by bisection, sixty halvings.
#[must_use]
pub fn float_level(layout: &Layout, density: f64, lift: f64) -> Option<f64> {
    let pieces = layout.segments.map(|s| Piece::standing(&s, BODY_DENSITY));
    let weight = layout.mass().value() * G;
    let net =
        |level: f64| pieces.iter().map(|p| density * p.volume * p.submerged(level) * G).sum::<f64>() + lift - weight;
    let top = pieces.iter().map(|p| det::max(p.a.y, p.b.y) + p.radius).fold(0.0, det::max);
    if net(top) < 0.0 {
        return None;
    }
    let (mut lo, mut hi) = (0.0, top);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if net(mid) < 0.0 { lo = mid } else { hi = mid }
    }
    Some(0.5 * (lo + hi))
}

/// The whole body's buoyancy fully under water of `density`, N.
#[must_use]
pub fn full_buoyancy(layout: &Layout, density: f64) -> f64 {
    density * layout.mass().value() / BODY_DENSITY * G
}
