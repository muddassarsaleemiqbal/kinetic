//! The disc mower's works: its engine, its bar with a disc for each of its own, two knives on each that are left, and the strip of field that goes by under it: grass ahead, stubble and its swath
//! behind, and what it has left standing.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{IRON, STEEL, Spin, Works};
use kn_shell::{Paint, Placed};
use kn_stress::machines::mowing::{Mowing, ROW};
use kn_units::Meters;

use super::{Turns, motor};

/// Where its bar lies, m before the row, and how many rows of the field are seen ahead of it and behind.
pub(super) const LIES: f64 = -0.2;
const SEEN: (usize, usize) = (10, 16);
/// Where the row's own blocks stand: farther from the middle than this, and nearer the eye, m.
const CLEAR: (f64, f64) = (0.95, 0.3);
/// How high the grass stands, the stubble and the swath.
const TALL: f64 = 0.5;
const STUBBLE: f64 = 0.05;
const SWATH: f64 = 0.2;
/// How deep it all stands in the ground.
const ROOTS: f64 = 0.03;
pub(super) const GRASS: Paint = Paint { rgb: [74, 128, 46], metal: false };
const CUT: Paint = Paint { rgb: [150, 158, 84], metal: false };
const LAID: Paint = Paint { rgb: [112, 146, 62], metal: false };
const ROCK: Paint = Paint { rgb: [138, 134, 126], metal: false };

/// Draws them.
pub(super) fn show(out: &mut Works, m: &Mowing, turns: &Turns) {
    motor(out, m.engine(), turns, &[1]);
    let spec = *m.bar().spec();
    let (pitch, count) = (spec.pitch.value(), m.bar().discs().len());
    let place = |n: usize| pitch * (index(n) - 0.5 * (index(count) - 1.0));
    out.put(
        Shape::cuboid(DVec3::new(spec.width().value(), 0.05, 0.24)),
        IRON,
        Placed::at(DVec3::new(0.0, 0.035, LIES)),
    );
    let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let (edge, far) = (spec.reach.value() - spec.blade.value(), spec.reach.value());
    for (n, disc) in m.bar().discs().iter().enumerate() {
        // Each pair turns toward itself; one whose hub has sheared stands.
        let way = if n % 2 == 0 { 1.0 } else { -1.0 };
        let on = Spin { angle: m.turned(), rate: turns.of(1).rate };
        let spin = if disc.sheared { Spin::default() } else { on.geared(way) };
        let hub = Placed::at(DVec3::new(place(n), 0.08, LIES)).turned(upright);
        out.shaft((0.03, edge), STEEL, &hub, spin);
        for k in disc.lost..2 {
            // Neighbours' knives stand a quarter turn apart, so that they pass each other.
            let angle = spin.angle + core::f64::consts::FRAC_PI_2 * (index(n % 2) + 2.0 * f64::from(k));
            out.blade((edge - spec.blade.value(), far, 0.048), IRON, &hub, Spin { angle, ..spin });
        }
    }
    field(out, m, place);
    for (off, n, across) in m.stones().filter(|(off, ..)| *off < ROW * index(SEEN.0)) {
        let shape = Shape::Sphere { radius: Meters::new(0.5 * across) };
        out.put(shape, ROCK, Placed::at(DVec3::new(place(n), 0.5 * across, LIES - 0.15 - off)));
    }
}

/// The strip of field round the bar. Each row of it keeps its own pieces from where it comes into sight until it goes out of it, and is then the
/// next one ahead; what is cut of it is scaled down, since a piece never changes its shape.
fn field(out: &mut Works, m: &Mowing, place: impl Fn(usize) -> f64) {
    let (pitch, count) = (m.bar().spec().pitch.value(), m.bar().discs().len());
    let (gone, rows) = m.field();
    let into = gone - ROW * (gone / ROW).floor();
    let (ahead, behind) = SEEN;
    let seen = ahead + behind;
    let mut under = 0;
    while ROW * index(under + 1) <= gone {
        under += 1;
    }
    for slot in 0..seen {
        // How many rows behind the one under the bar the row in this place is; `behind` and more are ahead of it.
        let back = (under + seen - slot) % seen;
        let row = rows.len().checked_sub(back + 1).and_then(|r| rows.get(r));
        let z = match back {
            // The one under the bar still stands before it, as far as it does.
            0 => LIES - 0.15 + into,
            _ if back < behind => LIES + 0.15 + ROW * index(back - 1) + into,
            _ => LIES - 0.15 - ROW * index(seen - back) + into,
        };
        for n in 0..count {
            // In quarters, so that a leaf's change is not seen as a shiver. It starts from the headland, cut before.
            let left = if back < behind { row.map_or(0.0, |r| r.get(n).copied().unwrap_or(1.0)) } else { 1.0 };
            let stands = (4.0 * left).round() / 4.0;
            // What stands before the row's own blocks would run through them.
            let clear = if z > CLEAR.1 && place(n).abs() > CLEAR.0 { 0.0 } else { 1.0 };
            // Its swath boards throw what it cuts in from both sides.
            let (height, paint) = if n > 1 && n + 2 < count { (SWATH, LAID) } else { (STUBBLE, CUT) };
            let mut put = |size: DVec3, paint, [wide, there]: [f64; 2]| {
                // It stands in the ground, not on it, so that no foot of it lies in one plane with a foot of the row's.
                let sunk = size + DVec3::Y * ROOTS;
                let at = Placed::at(DVec3::new(place(n), 0.5 * sunk.y * there - ROOTS, z));
                out.put(Shape::cuboid(sunk), paint, at.scaled(DVec3::new(wide, there, there).as_vec3()));
            };
            put(DVec3::new(0.94 * pitch, TALL, 0.96 * ROW), GRASS, [stands, if stands > 0.0 { clear } else { 0.0 }]);
            put(DVec3::new(0.92 * pitch, height, 0.94 * ROW), paint, [1.0, if stands < 1.0 { clear } else { 0.0 }]);
        }
    }
}

/// A small count as a number.
fn index(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}
