//! An articulated hauler (`docs/decisions.md` §1120, §1124): its front frame open to the eye, with the engine's crank, rods and pistons, its fan, its box and the shafts to
//! all three axles turning in it, its steering wheel, and the body with its load, which tips on its hinge. Its rams are a lab's to draw.

use kn_body::Pose;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::{Bit, Held, IRON, STEEL, Spin, VEIL, Works, rod, six};
use crate::Paint;

/// Its paint, and its load's.
const ORANGE: Paint = Paint { rgb: [214, 126, 40], metal: false };
const ROCK: Paint = Paint { rgb: [126, 118, 108], metal: false };
/// The six's bore, stroke and rod, m, and its cylinders' spacing.
const SIX: [f64; 4] = [0.125, 0.142, 0.222, 0.155];

/// Its body that tips: the front edge of its floor in the body's own frame, m, from which it runs back along `x`; its length, its sides' height and
/// its width; and the load in it as a block in the same frame, its middle and its size, none in an empty one.
#[derive(Clone, Copy, Debug)]
pub struct Tray {
    /// The body as it stands.
    pub on: Held,
    /// That edge.
    pub edge: DVec3,
    /// Those sizes.
    pub size: [f64; 3],
    /// That load.
    pub load: Option<[DVec3; 2]>,
}

/// The truck as a solver has it.
#[derive(Clone, Debug)]
pub struct Hauler {
    /// Its front frame, its rear one, the joint's yoke between them and its steering wheel.
    pub frames: [Held; 4],
    /// The front wheels' arms and the bogie's beams, with their half sizes, m.
    pub links: Vec<(Held, DVec3)>,
    /// The wheels, front left and right, then the bogie's left ones and right ones, with their radius and width, m.
    pub wheels: Vec<(Held, [f64; 2])>,
    /// Its crank and its shafts to the axles.
    pub turns: [Spin; 2],
    /// Its body.
    pub tray: Option<Tray>,
}

/// The front frame, its middle 1.6 m ahead of the joint and 1.5 m over the ground: rails, engine, cab, box, and the shafts ahead and back.
fn front(out: &mut Works, f: &Held, [crank, output]: [Spin; 2]) {
    for z in [-0.45, 0.45] {
        out.block(f, [3.3, 0.34, 0.09], [0.0, -0.45, z], ORANGE);
    }
    // The hood is only its roof on posts, so that the engine shows; its grille stands ahead of the fan.
    out.block(f, [1.7, 0.05, 1.5], [0.95, 0.85, 0.0], ORANGE);
    for (x, z) in [(0.15, -0.7), (0.15, 0.7), (1.75, -0.7), (1.75, 0.7)] {
        out.block(f, [0.07, 1.15, 0.07], [x, 0.26, z], IRON);
    }
    for z in [-0.6, -0.36, -0.12, 0.12, 0.36, 0.6] {
        out.block(f, [0.04, 0.95, 0.05], [1.82, 0.2, z], IRON);
    }
    // The cab: floor, seat, its back, posts and roof.
    out.block(f, [1.5, 0.06, 1.6], [-0.75, 0.42, 0.0], IRON);
    out.block(f, [0.5, 0.12, 0.5], [-0.75, 0.68, 0.0], VEIL);
    out.block(f, [0.12, 0.6, 0.5], [-1.0, 0.98, 0.0], VEIL);
    out.block(f, [1.6, 0.07, 1.7], [-0.75, 2.0, 0.0], ORANGE);
    for (x, z) in [(-1.45, -0.78), (-1.45, 0.78), (-0.02, -0.78), (-0.02, 0.78)] {
        out.block(f, [0.07, 1.55, 0.07], [x, 1.22, z], ORANGE);
    }
    // The engine over the front axle, its fan ahead and its flywheel behind, then the box, whose lower shaft goes both ways.
    let (engine, low) = (-0.12, -0.42);
    out.engine(&six(SIX), &f.along(1.0, engine, 0.0), crank);
    out.fan(&f.along(1.62, 0.12, 0.0), crank.geared(1.1));
    out.shaft((0.08, 0.24), IRON, &f.along(0.42, engine, 0.0), crank);
    for x in [0.28, -0.42] {
        out.put(Shape::cuboid(DVec3::new(0.02, 0.62, 0.62)), VEIL, f.along(x, engine - 0.08, 0.0));
    }
    out.shaft((0.62, 0.09), STEEL, &f.along(-0.07, low, 0.0), output);
    // The parking brake's disc on it, between its two calipers, and the retarder's housing round it.
    out.shaft((0.03, 0.2), STEEL, &f.along(-0.52, low, 0.0), output);
    for z in [-0.17, 0.17] {
        out.block(f, [0.12, 0.13, 0.07], [-0.52, low, z], IRON);
    }
    out.put(rod(0.16, 0.2), IRON, f.along(-0.22, low, 0.0));
    out.shaft((0.95, 0.05), STEEL, &f.along(0.72, low - 0.12, 0.0), output);
    out.shaft((1.0, 0.05), STEEL, &f.along(-1.08, low, 0.0), output);
}

/// The rear frame, its middle 2.7 m behind the joint and 0.45 m over the wheels': rails, the shaft along it to the bogie's two axles, and the
/// hinge its body tips on.
fn rear(out: &mut Works, f: &Held, output: Spin) {
    for z in [-0.4, 0.4] {
        out.block(f, [5.2, 0.3, 0.1], [0.1, 0.1, z], ORANGE);
    }
    for x in [-1.9, 0.4, 2.2] {
        out.block(f, [0.12, 0.2, 0.8], [x, 0.1, 0.0], IRON);
    }
    out.block(f, [0.16, 0.16, 1.7], [-2.3, 0.33, 0.0], IRON);
    out.shaft((4.4, 0.05), STEEL, &f.along(0.0, -0.07, 0.0), output);
}

/// The body on its hinge: its floor with the ribs under it, its sides, its front wall with the guard over the cab, and what is left of its load.
fn tray(out: &mut Works, f: &Held, t: &Tray) {
    let ([long, deep, wide], e) = (t.size, t.edge);
    let at = |x: f64, y: f64, z: f64| [e.x + x, e.y + y, z];
    out.block(f, [long, 0.05, wide], at(-0.5 * long, -0.025, 0.0), ORANGE);
    for k in [0.1, 0.35, 0.6, 0.85] {
        out.block(f, [0.12, 0.1, wide], at(-k * long, -0.09, 0.0), ORANGE);
    }
    for z in [-0.5 * wide, 0.5 * wide] {
        // Its foot in the floor, and the load's side in it.
        out.block(f, [long, deep + 0.02, 0.05], at(-0.5 * long, 0.5 * deep - 0.01, z), ORANGE);
        out.block(f, [long, 0.12, 0.14], at(-0.5 * long, deep, z), ORANGE);
    }
    out.block(f, [0.06, 1.3 * deep + 0.02, wide - 0.01], at(0.0, 0.65 * deep - 0.01, 0.0), ORANGE);
    out.block(f, [0.8, 0.06, wide], at(0.4, 1.3 * deep, 0.0), ORANGE);
    // Heaped, a layer on a layer: together as much as lies there.
    let Some([middle, size]) = t.load else { return };
    for (low, high, share) in [(0.0, 0.7, 1.0), (0.7, 1.05, 0.72), (1.05, 1.25, 0.36)] {
        let y = middle.y + size.y * (0.5 * (low + high) - 0.5);
        // Its rear face ahead of the sides' ends.
        let long = size.x * share - 0.04;
        out.block(f, [long, size.y * (high - low), (size.z + 0.02) * share], [middle.x + 0.015, y, 0.0], ROCK);
    }
}

impl Hauler {
    /// Its pieces, the lab's clock going at `speed`.
    #[must_use]
    pub fn bits(&self, speed: f64) -> Vec<Bit> {
        let mut out = Works::new(speed);
        let [ahead, behind, yoke, helm] = &self.frames;
        front(&mut out, ahead, self.turns);
        rear(&mut out, behind, self.turns[1]);
        if let Some(t) = &self.tray {
            tray(&mut out, &t.on, t);
        }
        out.put(rod(0.9, 0.16), IRON, yoke.at(DVec3::X * -0.25, DQuat::IDENTITY));
        out.block(yoke, [0.3, 0.7, 0.36], [0.05, 0.0, 0.0], IRON);
        out.helm(helm, ORANGE);
        for (on, half) in &self.links {
            out.put(Shape::Box { half_extents: *half }, IRON, on.along(0.0, 0.0, 0.0));
        }
        for pair in [[0, 1], [2, 4], [3, 5]] {
            let [Some((a, _)), Some((b, _))] = pair.map(|k| self.wheels.get(k)) else { continue };
            // The axle's housing from wheel to wheel.
            let way = b.pose.position - a.pose.position;
            let turn = DQuat::from_rotation_arc(DVec3::X, way.normalize_or(DVec3::Z));
            let middle = Held { pose: Pose::new(a.pose.position + 0.5 * way, turn), whirl: DVec3::ZERO };
            out.put(rod(way.length(), 0.13), IRON, middle.along(0.0, 0.0, 0.0));
            out.put(Shape::Sphere { radius: Meters::new(0.27) }, IRON, middle.along(0.0, 0.0, 0.0));
        }
        for (on, size) in &self.wheels {
            out.lugged(on, *size, ORANGE);
        }
        out.bits
    }
}
