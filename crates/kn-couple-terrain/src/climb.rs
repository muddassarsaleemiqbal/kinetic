//! How steeply the ground climbs ahead of a lip, for its cut (`kn_terrain_tool::Tool::slope`, `docs/decisions.md` §1202).
//!
//! The surface a wedge would come out of is read cell by cell as far as one would reach, four times its depth, and at least two cells and at most sixteen. The straight line through the surface over the lip that fits it best is its slope. It is
//! taken no steeper than the soil's own friction angle either way: what stands steeper is held by its cohesion or a kerb of it, and a wedge that long would run out of its top.

use kn_math::DVec3;
use kn_terrain_world::{CELL, CellPos};
use kn_units::{Meters, Radians};

/// How far a wedge reaches, over its depth, and the fewest and the most cells looked at.
const REACH: f64 = 4.0;
const CELLS: (u32, u32) = (2, 16);

/// The slope ahead of `at`, the way `ahead`, of a surface `over` the lip and `surface` high at each cell, both m over the same level, for a cut `deep` m in soil of friction angle `friction`.
pub(crate) fn climbs(
    (at, ahead): (DVec3, DVec3),
    (over, deep): (f64, f64),
    friction: Radians,
    surface: impl Fn(CellPos) -> f64,
) -> Radians {
    let (least, most) = CELLS;
    let mut sums = [0.0; 2];
    for n in 1..=most {
        let x = f64::from(n) * CELL.value();
        if n > least && x > REACH * deep {
            break;
        }
        let p = at + ahead * x;
        let rise = surface(CellPos::under(Meters::new(p.x), Meters::new(p.z))) - over;
        sums = [sums[0] + x * rise, sums[1] + x * x];
    }
    let lies = friction.value().max(0.0);
    Radians::new(libm::atan(sums[0] / sums[1]).clamp(-lies, lies))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bank that climbs at 1 in 5 is read as that whichever way it is met, a cliff as what its soil lies at, and level ground as level.
    #[test]
    fn it_reads_the_ground_ahead() {
        let slope = |c: CellPos| 0.2 * (crate::cutter::f64_of(c.x) + 0.5) * CELL.value();
        let from = DVec3::new(0.5 * CELL.value(), 0.0, 0.0);
        let friction = Radians::new(0.5);
        let up = climbs((from, DVec3::X), (0.2 * from.x, 0.3), friction, slope).value();
        let down = climbs((from, -DVec3::X), (0.2 * from.x, 0.3), friction, slope).value();
        assert!((up - 0.2f64.atan()).abs() < 1e-12 && (down + 0.2f64.atan()).abs() < 1e-12, "{up} {down}");
        assert_eq!(climbs((from, DVec3::X), (0.0, 0.3), friction, |_| 9.0), friction);
        assert_eq!(climbs((from, DVec3::X), (0.0, 0.3), friction, |_| 0.0).value(), 0.0);
    }
}
