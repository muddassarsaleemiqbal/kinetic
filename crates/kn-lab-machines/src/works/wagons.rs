//! Bench 5's two tank wagons, drawn: each barrel on its bogies with its wheels turning at the speed the wagon still
//! has, the diesel inside it as a slab lying on the free surface the solver holds, and the three baffles standing in
//! the second barrel. The slab is half the barrel because the barrels are half full, so it keeps its own size and
//! only leans and shifts, as a works piece must.

use core::f64::consts::FRAC_PI_2;

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{IRON, MARK, RUBBER, STEEL, Spin, Works};
use kn_shell::{Paint, Placed};
use kn_stress::machines::wagon::Pair;

use super::BEHIND;

/// How much smaller than life a wagon is drawn: a 14 m barrel does not fit the bench.
const SMALL: f64 = 0.14;
/// Where the two wagons stand along the row, m, and how high the barrel's axis lies.
const APART: f64 = 2.4;
const AXIS: f64 = 0.55;
/// A wheel's radius as drawn, m, and where the two pairs stand from the barrel's middle.
const WHEEL: f64 = 0.13;
const BOGIES: f64 = 0.35;
/// How many times the surface's lean is drawn: as it stands, since the slosh in a half full barrel is steep.
const MAGNIFIED: f64 = 1.0;
/// The diesel's colour.
const DIESEL: Paint = Paint { rgb: [146, 124, 72], metal: false };

/// Draws them.
pub(super) fn show(out: &mut Works, pair: &Pair) {
    for (k, wagon) in pair.wagons().iter().enumerate() {
        let x = if k == 0 { -APART } else { APART } * 0.5;
        let tank = wagon.tank();
        let size = SMALL * tank.spec().size;
        let middle = DVec3::new(x, AXIS, BEHIND);
        // The barrel, and the chassis under it.
        let barrel = Placed::at(middle);
        out.shaft((size.x, 0.5 * size.y), STEEL, &barrel, Spin { angle: 0.0, rate: 0.0 });
        out.put(
            Shape::cuboid(DVec3::new(size.x + 0.2, 0.08, 0.6 * size.z)),
            IRON,
            Placed::at(middle - DVec3::Y * (0.5 * size.y + 0.08)),
        );
        // The diesel's own free surface, as the solver holds it: a plate on the plane n . p = d, leaning as it leans.
        let (up, d) = tank.surface();
        let lean = DQuat::from_rotation_arc(DVec3::Y, lean_of(up, MAGNIFIED));
        let at = middle + SMALL * DVec3::new(up.x * d, up.y * d, 0.0);
        out.put(Shape::cuboid(DVec3::new(0.86 * size.x, 0.04, 0.82 * size.z)), DIESEL, Placed::at(at).turned(lean));
        // The baffles standing across the second barrel.
        for b in 0..tank.spec().baffles {
            let along = size.x * (f64::from(b) + 1.0) / f64::from(tank.spec().baffles + 1) - 0.5 * size.x;
            let plate = Shape::cuboid(DVec3::new(0.02, 0.8 * size.y, 0.8 * size.z));
            out.put(plate, MARK, Placed::at(middle + DVec3::X * along));
        }
        // Its wheels, turning as fast as it still rolls.
        let spin = Spin { angle: wagon.distance() / WHEEL, rate: wagon.speed() / WHEEL };
        for side in [-BOGIES, BOGIES] {
            let at = DVec3::new(x + side * size.x, WHEEL, BEHIND);
            wheel(out, at, spin);
        }
    }
}

/// The surface's normal, leaned `times` as far from upright as it stands, so a slosh of a few degrees is seen.
fn lean_of(up: DVec3, times: f64) -> DVec3 {
    let flat = DVec3::new(up.x, 0.0, up.z);
    (DVec3::Y + times * flat).normalize_or(DVec3::Y)
}

/// A wheelset at `at`, turning about the row's normal, with a mark to see it turn by.
fn wheel(out: &mut Works, at: DVec3, spin: Spin) {
    let faces = Placed::at(at).turned(DQuat::from_rotation_y(FRAC_PI_2));
    out.shaft((0.12, WHEEL), RUBBER, &faces, spin.geared(-1.0));
    out.shaft((0.14, 0.4 * WHEEL), MARK, &Placed { position: at + DVec3::Z * 0.02, ..faces }, spin.geared(-1.0));
}
