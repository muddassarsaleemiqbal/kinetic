//! The loom's stand: a battery, the fuse holder with what is in it, the wire and its return side by side on a board, and the blower at their end.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::draw::f32_of;
use kn_shell::works::{IRON, RUBBER, STEEL, Spin, VEIL, Works};
use kn_shell::{Paint, Placed};
use kn_stress::damage::{Fitted, Instruments, LoomReading, Workshop};

use super::STAND;

const CASE: Paint = Paint { rgb: [44, 48, 56], metal: false };
const BOARD: Paint = Paint { rgb: [176, 160, 128], metal: false };
const RED: Paint = Paint { rgb: [186, 40, 34], metal: false };
const GREEN: Paint = Paint { rgb: [60, 160, 78], metal: false };
const FLAME: Paint = Paint { rgb: [248, 150, 44], metal: false };

/// The stand's reading, where it is the one watched.
fn reading(bay: &Workshop) -> Option<LoomReading> {
    match bay.instruments() {
        Instruments::Loom(r) => Some(r),
        _ => None,
    }
}

/// Which pieces it is made of: a piece keeps its shape and its paint, so what changes them makes another set.
pub(super) fn state(bay: &Workshop) -> u8 {
    let Some(r) = reading(bay) else { return 0 };
    let fitted = match (r.fitted, r.blown) {
        (Fitted::Right, false) => 0,
        (Fitted::Right, true) => 1,
        (Fitted::Big, false) => 2,
        (Fitted::Big, true) => 3,
        (Fitted::Nail, _) => 4,
    };
    fitted + 5 * u8::from(r.smokes[1])
}

/// The wire's insulation at `celsius`: red, browned, black, then the copper's own glow.
const fn wire(celsius: f64) -> Paint {
    let rgb = if celsius < 140.0 {
        RED.rgb
    } else if celsius < 200.0 {
        [120, 52, 36]
    } else if celsius < 550.0 {
        [36, 30, 28]
    } else if celsius < 800.0 {
        [176, 52, 24]
    } else {
        [255, 142, 48]
    };
    Paint { rgb, metal: false }
}

/// Draws it.
pub(super) fn show(out: &mut Works, bay: &Workshop, spin: Spin) {
    let Some(r) = reading(bay) else { return };
    let at = |x: f64, y: f64, z: f64| STAND + DVec3::new(x, y, z);
    let mut put = |size: DVec3, paint: Paint, place: DVec3| out.put(Shape::cuboid(size), paint, Placed::at(place));
    // The board on its trestles, the battery and its posts, the fuse holder.
    put(DVec3::new(3.6, 0.05, 1.0), BOARD, at(0.0, 0.7, 0.0));
    for x in [-1.4, 1.4] {
        put(DVec3::new(0.1, 0.66, 0.8), IRON, at(x, 0.335, 0.0));
    }
    put(DVec3::new(0.6, 0.42, 0.42), CASE, at(-1.42, 0.945, 0.0));
    for (x, paint) in [(-1.6, STEEL), (-1.24, RED)] {
        put(DVec3::new(0.07, 0.08, 0.07), paint, at(x, 1.19, 0.1));
    }
    put(DVec3::new(0.3, 0.1, 0.24), CASE, at(-0.75, 0.785, 0.1));
    let (tall, paint) = match r.fitted {
        Fitted::Right => (0.14, RED),
        Fitted::Big => (0.14, GREEN),
        Fitted::Nail => (0.05, STEEL),
    };
    let paint = if r.blown { CASE } else { paint };
    put(DVec3::new(0.18, tall, 0.06), paint, at(-0.75, 0.835 + 0.5 * tall, 0.1));
    // The wire along the board with its return behind it, on one another where the insulation is gone.
    let near = if r.shorted { 0.05 } else { 0.075 };
    let run = |z: f64, middle: f64| {
        (0..=10).map(move |k| {
            let s = f64::from(k) / 10.0;
            let bulge = 4.0 * s * (1.0 - s);
            at(-0.6 + 1.55 * s, 0.77, z + (middle - z) * bulge)
        })
    };
    let hot: Vec<DVec3> = run(0.1, near).collect();
    for (place, shape) in kn_shell::line::pieces(&hot, 0.05) {
        out.put(shape, wire(r.wire.0), place);
    }
    let back: Vec<DVec3> = run(-0.1, 0.0).collect();
    for (place, shape) in kn_shell::line::pieces(&back, 0.05) {
        out.put(shape, RUBBER, place);
    }
    out.rope(&[at(-1.24, 1.24, 0.1), at(-1.05, 1.24, 0.1), at(-0.9, 0.86, 0.1)], 0.035);
    out.rope(&[at(-1.6, 1.24, 0.1), at(-1.6, 1.3, -0.2), at(-0.9, 1.0, -0.26), at(-0.6, 0.77, -0.1)], 0.035);
    // The blower: its motor, its wheel's blades and the ring they blow through, its axle towards the eye.
    let facing = DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    let hub = at(1.36, 1.24, 0.12);
    out.shaft((0.3, 0.1), CASE, &Placed::at(hub).turned(facing), spin);
    for k in 0..6 {
        let blade = Spin { angle: spin.angle + core::f64::consts::TAU * f64::from(k) / 6.0, rate: spin.rate };
        let plane = hub + DVec3::Z * (0.04 + 0.007 * f64::from(k));
        out.blade((0.1, 0.36, 0.12), STEEL, &Placed::at(plane).turned(facing), blade);
    }
    out.put(Shape::cuboid(DVec3::new(0.12, 0.42, 0.12)), IRON, Placed::at(at(1.36, 0.94, -0.06)));
    out.rope(&[at(0.95, 0.77, 0.1), at(1.2, 0.8, 0.1), at(1.28, 1.16, 0.0)], 0.03);
    // Its smoke, thicker as it gets hotter, and its fire.
    let smoke = if r.smokes[0] { ((r.wire.0 - 200.0) / 400.0).clamp(0.1, 1.0) } else { 0.0 };
    let rises = 0.3 * (r.time * 0.6).rem_euclid(1.0);
    for k in 0..4 {
        let k = f64::from(k);
        let size = 0.02 + smoke * (0.1 + 0.05 * k);
        let puff = Shape::Sphere { radius: kn_units::Meters::new(0.2) };
        let scale = f32_of(size / 0.2);
        let place = Placed::at(at(-0.3 + 0.3 * k, 0.86 + smoke * (0.2 + 0.2 * k + rises), 0.0));
        out.put(puff, VEIL, place.scaled([scale; 3].into()));
    }
    if r.smokes[1] {
        for k in 0..5 {
            let k = f64::from(k);
            let tall = 0.16 + 0.05 * kn_math::det::sin(9.0 * r.time + 2.1 * k);
            let place = at(-0.45 + 0.17 * k, 0.8 + 0.5 * tall, 0.05);
            let flame = Shape::cuboid(DVec3::new(0.07, 0.2, 0.05));
            out.put(flame, FLAME, Placed::at(place).scaled([1.0, f32_of(tall / 0.2), 1.0].into()));
        }
    }
    // The rag last: a piece keeps the shape it was first drawn with, so what comes and goes stands behind the others.
    if r.jammed {
        out.put(Shape::cuboid(DVec3::new(0.16, 0.3, 0.06)), BOARD, Placed::at(hub + DVec3::new(0.2, 0.16, 0.13)));
    }
}
