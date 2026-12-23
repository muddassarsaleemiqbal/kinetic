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
const LIES: f64 = 1.6;
const SEEN: (usize, usize) = (16, 26);
/// How high the grass stands, the stubble and the swath.
const TALL: f64 = 0.5;
const STUBBLE: f64 = 0.05;
const SWATH: f64 = 0.2;
const GRASS: Paint = Paint { rgb: [74, 128, 46], metal: false };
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
    let (gone, rows) = m.field();
    let into = gone - ROW * (gone / ROW).floor();
    let (ahead, behind) = SEEN;
    let (mut put, step) = (
        |size: DVec3, paint, x: f64, z: f64| {
            out.put(Shape::cuboid(size), paint, Placed::at(DVec3::new(x, 0.5 * size.y, z)));
        },
        0.96 * ROW,
    );
    for k in 0..ahead {
        let z = LIES - 0.15 - ROW * index(k) - (ROW - into);
        for n in 0..count {
            put(DVec3::new(0.94 * pitch, TALL, step), GRASS, place(n), z);
        }
    }
    for k in 0..behind {
        let row = rows.len().checked_sub(k + 1).and_then(|r| rows.get(r));
        let z = LIES + 0.15 + ROW * index(k) + into;
        for n in 0..count {
            let left = row.and_then(|r| r.get(n)).copied().unwrap_or(1.0);
            // In quarters, so that few shapes are drawn.
            let stands = (4.0 * left).round() / 4.0;
            // Its swath boards throw what it cuts in from both sides.
            let (height, paint) = if n > 1 && n + 2 < count { (SWATH, LAID) } else { (STUBBLE, CUT) };
            if stands >= 1.0 {
                put(DVec3::new(0.94 * pitch, TALL, step), GRASS, place(n), z);
                continue;
            }
            put(DVec3::new(0.94 * pitch, height, step), paint, place(n), z);
            if stands > 0.0 {
                put(DVec3::new(stands * pitch, TALL, step), GRASS, place(n), z);
            }
        }
    }
    for (off, n, across) in m.stones().filter(|(off, ..)| *off < ROW * index(ahead)) {
        let shape = Shape::Sphere { radius: Meters::new(0.5 * across) };
        out.put(shape, ROCK, Placed::at(DVec3::new(place(n), 0.5 * across, LIES - 0.15 - off)));
    }
}

/// A small count as a number.
fn index(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}
