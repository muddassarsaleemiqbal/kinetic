#![allow(clippy::unwrap_used, clippy::indexing_slicing)]
use kn_math::DVec3;
use kn_terrain_world::{CELL, CellPos};
use kn_units::Meters;

use super::{Wheel, crossed_cells};

/// A wheel at `(x, z)` heading `turn` rad from east.
fn wheel((x, z): (f64, f64), turn: f64) -> Wheel {
    let (sin, cos) = kn_math::det::sin_cos(turn);
    let (forward, right) = (DVec3::new(cos, 0.0, sin), DVec3::new(-sin, 0.0, cos));
    let half = Meters::new(0.1);
    Wheel { centre: DVec3::new(x, 0.4, z), forward, right, free: 0.5, half, width: 0.3, travel: 0.1 }
}

/// Two thousand lines drawn at random, some along the cells' own ways and some from a border or a corner: each stretch begins where
/// the last one ends, from one end of the line to the other, none is empty, and its cell is the one its middle lies in.
#[test]
fn a_line_is_cut_into_the_cells_it_lies_in() {
    let mut state = 11_u64;
    let mut draw = || {
        state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        f64::from(u32::try_from(state >> 32).unwrap()) / f64::from(u32::MAX)
    };
    let mut met = 0;
    for k in 0..2000 {
        let far = if k % 5 == 0 { 20_000.0 } else { 3.0 };
        let whole = |v: f64| if k % 3 == 0 { libm::round(v / CELL.value()) * CELL.value() } else { v };
        let at = (whole(far * (draw() - 0.5)), whole(far * (draw() - 0.5)));
        let quarter = core::f64::consts::FRAC_PI_4;
        let turn = if k % 4 == 0 { f64::from(k % 8) * quarter } else { 8.0 * quarter * draw() };
        let (lane, reach) = (0.3 * (draw() - 0.5), 0.2 + 0.6 * draw());
        let w = wheel(at, turn);
        let mut cells = Vec::new();
        crossed_cells(&w, lane, reach, &mut cells);
        assert!(cells.first().unwrap().1 == -reach && cells.last().unwrap().2 == reach, "{at:?}, {turn}");
        assert!(cells.windows(2).all(|two| two[0].2 == two[1].1));
        for (cell, from, to) in cells {
            let mid = w.centre + w.right * lane + w.forward * (0.5 * (from + to));
            assert!(to > from, "from {from} to {to}");
            // One no longer than what a border is wide may be laid to either side of it.
            let under = CellPos::under(Meters::new(mid.x), Meters::new(mid.z));
            assert!(
                cell == under || to - from < 1e-8,
                "{cell:?}, not {under:?}, from {from} to {to} at {at:?}, {turn}"
            );
            met += 1;
        }
    }
    assert!(met > 20_000, "{met} cells");
}
