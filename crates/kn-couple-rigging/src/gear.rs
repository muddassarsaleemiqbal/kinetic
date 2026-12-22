//! What lifting gear loses by how it is used: a shackle pulled sideways, a hook past its proof load, a wire rope bent over an edge,
//! a web left in the sun.

use kn_math::det;
use kn_units::{Kilograms, Meters, Newtons, Radians, Seconds};

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// What a forged shackle breaks at over its working load limit (The Crosby Group, G-209 and G-2130: a design factor of 6).
const SHACKLE: f64 = 6.0;
/// The share of its limit a shackle keeps pulled this many degrees off its line (The Crosby Group's catalogue, "side loading reduction chart", each
/// band's far end).
const ASIDE: [(f64, f64); 8] =
    [(0.0, 1.0), (10.0, 1.0), (20.0, 0.85), (30.0, 0.75), (45.0, 0.70), (55.0, 0.60), (70.0, 0.55), (90.0, 0.50)];
/// How much wider a grade 8 hook's throat stays after its proof load of 2.5 times its limit, and as it breaks at 4 times (EN 1677-1 asks that it
/// keep its shape at the one and bend well before the other; the shares are estimates).
const PROOFED: f64 = 0.01;
const GIVES: f64 = 0.25;
const PROOF: f64 = 2.5;
const BREAKS: f64 = 4.0;
/// How far a throat opens before its latch no longer reaches its tip (an estimate from its overlap).
pub const LATCH: f64 = 0.10;
/// What the sun takes of a polyester web's strength, and how fast it comes to that (the Web Sling and Tie Down Association's outdoor exposure of
/// 1997 to 2004: some 30 % within the first twelve months, and no more after).
const SUNNED: f64 = 0.30;
const FADES: f64 = 0.35 * 365.25 * 86_400.0;

/// The load that breaks a shackle of working load limit `wll` pulled `aside` off its line, its pin and bow bent.
#[must_use]
pub fn shackle(wll: Kilograms, aside: Radians) -> Newtons {
    let angle = aside.value().abs().to_degrees().min(90.0);
    let band = ASIDE.windows(2).find_map(|w| match w {
        [(a, x), (b, y)] if angle <= *b => Some(x + (y - x) * (angle - a).max(0.0) / (b - a)),
        _ => None,
    });
    Newtons::new(G * wll.value() * SHACKLE * band.unwrap_or(0.5))
}

/// How much wider a hook's throat stays, as a share of itself, after `load`, for one whose limit is `limit`: a steep power of the load through its
/// proof and its breaking load, as steel that hardens goes.
#[must_use]
pub fn hook_opens(load: Newtons, limit: Newtons) -> f64 {
    let hardens = det::ln(GIVES / PROOFED) / det::ln(BREAKS / PROOF);
    PROOFED * det::pow((load.value() / (PROOF * limit.value())).max(0.0), hardens)
}

/// The share of its strength a wire rope of diameter `rope` keeps bent round `bend` across, standing still: `1 − 0.5 / √(D / d)`, the riggers' rule for a sling on a
/// hook or an edge: half round its own diameter, nine tenths round 25 times it.
#[must_use]
pub fn wire_over(bend: Meters, rope: Meters) -> f64 {
    let ratio = (bend.value() / rope.value()).max(0.0);
    (1.0 - 0.5 / det::sqrt(ratio.max(0.25))).max(0.0)
}

/// The share of its strength a polyester web keeps after `out` in full sun.
#[must_use]
pub fn web_sunned(out: Seconds) -> f64 {
    1.0 - SUNNED * (1.0 - det::exp(-out.value().max(0.0) / FADES))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 4.75 t shackle breaks at 28.5 t in line, 20 t at 45° and 14 t square across; a hook keeps its throat to 1 % at its proof load, and past three times its limit its latch
    /// has nothing to lie on; a sling keeps three quarters over four of its own diameters.
    #[test]
    fn gear_loses_by_how_it_is_used() {
        let tonnes = |deg: f64| shackle(Kilograms::new(4750.0), Radians::new(deg.to_radians())).value() / G / 1e3;
        for (deg, breaks) in [(0.0, 28.5), (45.0, 19.95), (90.0, 14.25)] {
            assert!((tonnes(deg) - breaks).abs() < 1e-6, "{deg}: {}", tonnes(deg));
        }
        let limit = Newtons::new(1e4);
        let opens = |over: f64| hook_opens(limit * over, limit);
        assert!(opens(1.0) < 1e-4 && (opens(2.5) - 0.01).abs() < 1e-12 && (opens(4.0) - 0.25).abs() < 1e-12);
        assert!(opens(3.2) < LATCH && opens(3.6) > LATCH);
        assert!((wire_over(Meters::new(0.08), Meters::new(0.02)) - 0.75).abs() < 1e-12);
        let year = Seconds::new(365.25 * 86_400.0);
        assert!((web_sunned(year) - 0.717).abs() < 1e-3 && web_sunned(year * 3.0) > 0.7);
    }
}
