//! Soil pushed out of a rut, heaped beside it: it rolls down and away from the rut to where the heap's side is no
//! steeper than the soil's angle of repose, within the step that pushed it. Dropped whole on the first cell beside the
//! rut, a wide track's soil stood there as a wall one cell wide and sank to a heap over the next tenths of a second
//! (`docs/decisions.md` §563).

use kn_terrain_soil::SoilKind;

use crate::coord::{CellPos, UNIT, UNITS_PER_CELL};
use crate::press::f64_of;
use crate::world::World;

/// How far soil rolls from the rut's edge at most, cells: 3.2 m, the foot of a heap over 2 m high.
pub(crate) const HEAPED: i64 = 26;

impl World {
    /// Heaps `ticks` of soil, by kind, pushed out over `edge` away from the rut, along `out` (cells east and south; its
    /// length says nothing). From the edge it goes on for as long as the next cell out lies lower than the side of a
    /// heap at the angle of repose, and is left on the first cell where it does not. With no direction it stays on
    /// `edge`. Every tick is left somewhere.
    pub fn heap(&mut self, edge: CellPos, out: [i64; 2], ticks: [u64; 8]) {
        let Some(kind) = most(ticks) else { return };
        let mut walk = self.walk();
        // The surface, solid and loose, in 40 µm units.
        let mut top =
            |cell: CellPos| f64_of(walk.solid_units(cell)) + walk.loose_high(cell) * UNIT.value() / UNIT.value();
        let repose = self.lies(edge, kind, self.loose_deep(edge)).value();
        let steps = out[0].abs().max(out[1].abs());
        let at = |n: i64| match steps {
            0 => edge,
            _ => CellPos::new(edge.x + nearest(out[0] * n, steps), edge.z + nearest(out[1] * n, steps)),
        };
        let slope = libm::tan(repose) * f64_of(UNITS_PER_CELL);
        let mut here = (edge, top(edge));
        for next in (1..=HEAPED).map(at) {
            let run = libm::hypot(f64_of(next.x - here.0.x), f64_of(next.z - here.0.z));
            let high = top(next);
            if here.1 - high <= slope * run {
                break;
            }
            here = (next, high);
        }
        self.deposit_all(here.0, ticks);
    }
}

/// The kind with the most ticks, the lower kind on a tie; `None` for no soil.
fn most(ticks: [u64; 8]) -> Option<SoilKind> {
    let most = ticks.into_iter().max().filter(|&n| n > 0)?;
    SoilKind::ALL.into_iter().zip(ticks).find(|&(_, n)| n == most).map(|(kind, _)| kind)
}

/// `a / b` to the nearest whole number, halves away from zero, for a positive `b`.
const fn nearest(a: i64, b: i64) -> i64 {
    (2 * a + if a < 0 { -b } else { b }) / (2 * b)
}
