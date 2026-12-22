//! A B-series screw's thrust and torque in all four quadrants, by the advance angle `β = atan2(V_A, 0.7 π n D)`:
//! ahead (0° to 90°), stopped or turned back while the ship still runs ahead (90° to 180°), astern (180° to 270°) and
//! turning ahead while it runs astern (270° to 360°).
//!
//! Between bollard and the advance ratio of its own pitch, `0 ≤ J ≤ P/D`, a screw turning ahead is read from the
//! polynomials ([`super::series`]), which cover any blade count, area and pitch closely. Everywhere else it is read from
//! the measured four-quadrant series ([`super::angles`]) of the four-bladed screws nearest it: along the pitch at an
//! area ratio of 0.70, plus what the area alone changes at `P/D` 1.0 (the torque's share of that in proportion to the
//! pitch, as torque follows thrust by `P / 2π`). A screw's other blade counts read as four of the same area: against the
//! report's own series of B3-65, B5-75, B6-80 and B7-85 this is within 5 %, 1.5 %, 2.5 % and 4 % of the greatest thrust
//! (root mean square over all angles, by the first 13 terms).
//!
//! Where the two meet they differ by a few hundredths. The difference is carried on past the seam and fades over 20°,
//! so neither force ever jumps.

use kn_math::det;

use super::angles::{AREAS, BROAD, PITCHED, PITCHES, Series};
use super::series::BSeries;

/// The angle over which the polynomials' difference from the series fades, 20°, rad.
const FADE: f64 = core::f64::consts::PI / 9.0;

/// `0.7 π`: the blade's speed at 0.7 of the radius over `n D`.
const AT_07: f64 = 0.7 * core::f64::consts::PI;

/// Thrust and torque over `½ ρ (V_A² + (0.7 π n D)²) (π/4) D²` and that times `D`: `C_T*` and `C_Q*`.
pub(super) type Star = [f64; 2];

/// Where `x` lies among the rising `at`: the two either side of it and the second's share, held at the ends.
pub(super) fn between<'a, T>(at: &[f64], what: &'a [T], x: f64) -> Option<(&'a T, &'a T, f64)> {
    let last = at.len().checked_sub(1)?;
    let i = at.iter().take(last).rposition(|&a| a <= x).unwrap_or(0);
    let (a, b) = (at.get(i)?, at.get(i + 1)?);
    Some((what.get(i)?, what.get(i + 1)?, det::clamp((x - a) / (b - a), 0.0, 1.0)))
}

/// `C_T*` and `C_Q*` by the series for the screw of `pitch` and `area`, at the angle of cosine `c` and sine `s`.
fn measured(pitch: f64, area: f64, (c, s): (f64, f64)) -> Star {
    let (Some((low, high, p)), Some((narrow, broad, a))) =
        (between(&PITCHES, &PITCHED, pitch), between(&AREAS, &BROAD, area))
    else {
        return [0.0; 2];
    };
    let read = |series: &Series| {
        // The sum of A cos kβ + B sin kβ, each next cosine and sine by the angle's own.
        let mut turn = (1.0, 0.0);
        let mut sum = [0.0; 2];
        for [at, bt, aq, bq] in series {
            sum[0] += at * turn.0 + bt * turn.1;
            sum[1] += aq * turn.0 + bq * turn.1;
            turn = (turn.0 * c - turn.1 * s, turn.1 * c + turn.0 * s);
        }
        [sum[0] / 100.0, -sum[1] / 1000.0]
    };
    let mix = |a: Star, b: Star, share: f64| [a[0] + (b[0] - a[0]) * share, a[1] + (b[1] - a[1]) * share];
    let pitched = mix(read(low), read(high), p);
    let square = mix(read(narrow), read(broad), a);
    let [_, _, middle, ..] = BROAD;
    let plain = read(middle);
    [pitched[0] + square[0] - plain[0], pitched[1] + (square[1] - plain[1]) * pitch]
}

/// `C_T*` and `C_Q*` by the polynomials at the advance ratio `advance`.
fn fitted(screw: &BSeries, advance: f64) -> Star {
    let over = core::f64::consts::FRAC_PI_8 * (advance * advance + AT_07 * AT_07);
    [screw.thrust_coefficient(advance) / over, screw.torque_coefficient(advance) / over]
}

/// `C_T*` and `C_Q*` of `screw` with its blades passing at `tip = 0.7 π n D` and the water coming on at `ahead`, neither
/// both nothing nor inside `0 ≤ J ≤ P/D`, where the polynomials are read as they are.
pub(super) fn star(screw: &BSeries, tip: f64, ahead: f64) -> Star {
    let speed = det::sqrt(tip * tip + ahead * ahead);
    let of = |advance: f64| {
        let s = det::sqrt(advance * advance + AT_07 * AT_07);
        (AT_07 / s, advance / s)
    };
    let here = measured(screw.pitch_ratio, screw.area_ratio, (tip / speed, ahead / speed));
    // The nearer seam: bollard for water from astern, the pitch's own advance for water from ahead.
    let seam = if ahead < 0.0 { 0.0 } else { screw.pitch_ratio };
    let past = det::atan2(ahead, tip) - det::atan2(seam, AT_07);
    let left = 1.0 - past.abs() / FADE;
    if left <= 0.0 {
        return here;
    }
    let (fit, series) = (fitted(screw, seam), measured(screw.pitch_ratio, screw.area_ratio, of(seam)));
    let share = left * left * (3.0 - 2.0 * left);
    [here[0] + (fit[0] - series[0]) * share, here[1] + (fit[1] - series[1]) * share]
}

/// How far the blades of a screw of `pitch` are stalled at `advance`, 0 to 1: not at all where they work, turning ahead
/// or astern from bollard to their own pitch's advance, and wholly from 20° either side of that.
pub(super) fn stalled(pitch: f64, advance: f64) -> f64 {
    let (at, most) = (det::atan2(advance, AT_07), det::atan2(pitch, AT_07));
    let past = det::clamp(det::max(-at, at - most) / FADE, 0.0, 1.0);
    past * past * (3.0 - 2.0 * past)
}
