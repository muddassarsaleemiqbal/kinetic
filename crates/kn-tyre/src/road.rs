//! The road's own friction against the reference road's, under ice and snow (`weather-precip.md` §2.4 and §4).
//!
//! Svendenius (2007) fitted the brush model to braking and cornering tests on one set of tyres at Hällered and
//! Arjeplog: the peak friction was 1.04 to 1.16 on dry asphalt, 0.40 to 0.41 on packed snow (winter tyre) and 0.077
//! to 0.10 on ice (summer and winter tyres). Against a 1.10 dry road that is 0.36 on snow and 0.08 on ice, inside
//! the 0.08 to 0.15 the design gives for black ice. Ice thinner than half the road's texture depth leaves the
//! texture's peaks through it, the same depth the water film keeps (`kn-weather-surface`'s film), and the grip falls
//! smoothly from the bare road's to the ice's as it thickens to that; snow does the same as it lies up to 10 mm deep,
//! enough to cover any road's texture. Where both lie the lower grip holds.
//!
//! Water standing on ice makes it worse still. The runway condition matrix that aviation regulators share puts wet ice
//! in a class of its own under ice (Transport Canada AC 700-057: code 0 against 1), Hodgkinson (1973) found a tread's
//! friction falling to about nothing on melting ice, and Sokolovskij's measurements on smooth ice (2007) run from 0.054
//! to 0.19. The wet end is taken as that lowest value, 0.054, reached under 0.05 mm of water; the thickness is an
//! estimate, more than the roughness of a frozen film.
//!
//! Hodgkinson, G.T. (1973). "Winter traction: effect of tread compound". *Highway Research Record* 477.
//!
//! Sokolovskij, E. (2007). "Automobile braking and traction characteristics on the different road surfaces".
//! *Transport* 22(4), as tabled by Shenvi (2020), MS thesis, Virginia Tech, Table 2-1.
//!
//! Tyres sliding on packed snow melt its top, which freezes again as ice, and polish it: glazed snow holds 0.10 to 0.18
//! (`terrain.md` §3.6), and snow glazed in part holds in proportion between the two.
//!
//! Svendenius, J. (2007). *Tire modeling and friction estimation*, PhD thesis, Lund University, Tables 4 to 12.

use kn_units::Meters;

/// The peak friction of the reference dry road (Svendenius 2007, Table 12: 1.04 to 1.16).
const DRY: f64 = 1.10;

/// The peak friction on ice, without studs (Svendenius 2007, Tables 4 and 6: 0.077 to 0.10).
const ICE: f64 = 0.088;

/// The peak friction on ice with water standing on it (Sokolovskij 2007: smooth ice from 0.054).
const WET_ICE: f64 = 0.054;

/// The water that makes ice as slippery as it gets, m (an estimate).
const WETS: f64 = 0.000_05;

/// The peak friction of a winter tyre on packed snow (Svendenius 2007, Tables 6 and 7: 0.36 to 0.41).
const SNOW: f64 = 0.40;

/// The peak friction on snow polished to glaze: the middle of `terrain.md` §3.6's 0.10 to 0.18.
const GLAZED: f64 = 0.14;

/// The snow that covers a road's texture whole, m.
const SNOW_COVERS: f64 = 0.010;

/// The texture depth taken where the road gives none: Gallaway's reference 1.0 mm.
const REFERENCE_TEXTURE: f64 = 0.001;

/// A smooth step from 0 at `x ≤ 0` to 1 at `x ≥ 1`.
fn smooth(x: f64) -> f64 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// The grip multiplier of a road whose texture is `texture` deep under `ice`, with `water` standing on it, and `snow`:
/// 1 on a bare road, 0.08 on dry ice at least half the texture deep and 0.05 on wet ice, 0.36 under 10 mm of snow or
/// more, 0.13 where that is `glazed` whole. A texture of 0 is the reference road's 1 mm. What water does to a road without ice is the tread's
/// (`crate::wet`).
#[must_use]
pub fn road_grip(water: Meters, ice: Meters, (snow, glazed): (Meters, f64), texture: Meters) -> f64 {
    let depth = if texture.value() > 0.0 { texture.value() } else { REFERENCE_TEXTURE };
    let half = 0.5 * depth;
    let peak = ICE - (ICE - WET_ICE) * smooth(water.value().max(0.0) / WETS);
    let iced = 1.0 - (1.0 - peak / DRY) * smooth(ice.value().max(0.0) / half);
    let packed = SNOW + (GLAZED - SNOW) * glazed.clamp(0.0, 1.0);
    let snowed = 1.0 - (1.0 - packed / DRY) * smooth(snow.value().max(0.0) / SNOW_COVERS);
    iced.min(snowed)
}

#[cfg(test)]
mod tests;
