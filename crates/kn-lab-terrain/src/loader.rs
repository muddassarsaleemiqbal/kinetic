//! Bench 15's wheel loader (`PLAN.md` §14.2): its frames open to the eye, with the engine's crank, rods and pistons, its fan, the pump on
//! its crank and the shafts from the box to both axles turning in them, its arms and its Z-bar as plates and its bucket as a shell with
//! the soil in it. The rams are drawn as the bodies they are (`look`); everything else is placed by the solver's own bodies and angles.

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, Shape, World};
use kn_shell::works::{Bit, Crank, IRON, RUBBER, STEEL, Spin, Throw, VEIL, Works};
use kn_shell::{Cast, Dress, Leap, Paint, Placed};
use kn_stress::machines::loader::{Bodies, Reading};
use kn_stress::terrain::benches::Cabs;
use kn_units::Meters;

use crate::sim::Lab;

/// Its paint, and the glass and seat's dark.
const YELLOW: Paint = Paint { rgb: [222, 170, 40], metal: false };
const GRAVEL: Paint = Paint { rgb: [128, 120, 106], metal: false };
/// The six's bore, stroke and rod, m, and its cylinders' spacing; its crank's height and its rear end in the rear frame, from its middle.
const SIX: [f64; 4] = [0.107, 0.124, 0.192, 0.135];
const CRANK: [f64; 2] = [-0.95, -0.35];
/// The tyre's lugs: how many, and how tall, m.
const LUGS: u32 = 22;
const TALL: f64 = 0.035;
/// What its bucket holds heaped, kg of gravel.
const FULL: f64 = 5_600.0;

/// A piece of a loader, by the loader and its place in the list.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) struct Piece(usize, usize);

/// The bodies drawn here and not by their shapes.
pub(crate) fn own(cabs: Option<&Cabs>) -> Vec<BodyId> {
    let Some(Cabs::Loaders(cabs)) = cabs else { return Vec::new() };
    cabs.bodies()
        .flat_map(|(b, shafts)| {
            let mains = [b.rear, b.front, b.axle, b.arms, b.crank, b.link, b.bucket, b.helm];
            mains.into_iter().chain(b.wheels).chain(shafts.iter().copied())
        })
        .collect()
}

/// Where a body is and how it moves.
struct Frame {
    pose: Pose,
    whirl: DVec3,
}

impl Frame {
    fn of(world: &World, body: BodyId) -> Option<Self> {
        Some(Self { pose: world.pose(body)?, whirl: world.velocity(body)?.1 })
    }

    /// A place in it, turned by `turn` there.
    fn at(&self, p: DVec3, turn: DQuat) -> Placed {
        let there = self.pose.compose(&Pose::new(p, turn));
        Placed::of(&there).whirling_about(self.whirl, self.pose.position)
    }

    /// A block `size` with its middle at `p`.
    fn block(&self, out: &mut Works, size: [f64; 3], p: [f64; 3], paint: Paint) {
        out.put(Shape::cuboid(DVec3::from_array(size)), paint, self.at(DVec3::from_array(p), DQuat::IDENTITY));
    }
}

/// A rod along `x`.
const fn rod(long: f64, radius: f64) -> Shape {
    Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(radius) }
}

/// The rear frame: rails, counterweight, cab, engine, pump, fan, box and the shaft to the rear axle.
fn rear(out: &mut Works, f: &Frame, [crank, output]: [Spin; 2]) {
    for z in [-0.42, 0.42] {
        f.block(out, [3.5, 0.32, 0.08], [0.0, -0.52, z], YELLOW);
    }
    f.block(out, [0.34, 0.95, 1.9], [-1.70, -0.10, 0.0], YELLOW);
    // The hood is only its roof, on four posts, so that the engine shows.
    f.block(out, [1.75, 0.05, 1.3], [-0.70, 0.78, 0.0], YELLOW);
    for (x, z) in [(-1.5, -0.6), (-1.5, 0.6), (0.12, -0.6), (0.12, 0.6)] {
        f.block(out, [0.06, 1.1, 0.06], [x, 0.22, z], IRON);
    }
    // The cab: floor, seat, its back, posts and roof.
    f.block(out, [1.35, 0.06, 1.4], [1.05, 0.36, 0.0], IRON);
    f.block(out, [0.5, 0.12, 0.5], [0.85, 0.62, 0.0], VEIL);
    f.block(out, [0.12, 0.6, 0.5], [0.60, 0.92, 0.0], VEIL);
    f.block(out, [1.45, 0.07, 1.5], [1.05, 2.02, 0.0], YELLOW);
    for (x, z) in [(0.42, -0.68), (0.42, 0.68), (1.68, -0.68), (1.68, 0.68)] {
        f.block(out, [0.07, 1.62, 0.07], [x, 1.2, z], YELLOW);
    }
    // The engine lies along the frame, its flywheel ahead, to the converter and the box; its fan behind it.
    let [bore, stroke, rod_long, pitch] = SIX;
    let third = core::f64::consts::TAU / 3.0;
    let throws = [0.0, 1.0, 2.0, 2.0, 1.0, 0.0].into_iter().zip([0.0, 4.0, 2.0, 5.0, 1.0, 3.0]).enumerate();
    let throws = throws.map(|(k, (turn, fires))| Throw {
        along: pitch * (f64::from(u32::try_from(k).unwrap_or(0)) - 2.5),
        bank: 0.0,
        turn: third * turn,
        fires: third * fires,
    });
    let [behind, height] = CRANK;
    let along = |x: f64, y: f64| f.at(DVec3::new(x, y, 0.0), DQuat::IDENTITY);
    out.engine(&Crank { bore, stroke, rod: rod_long, throws: throws.collect() }, &along(behind + 0.45, height), crank);
    fan(out, &along(behind - 0.35, 0.05), crank.geared(1.1));
    let wheel = along(behind + 0.98, height);
    out.shaft((0.07, 0.21), IRON, &wheel, crank);
    // The pump on the box's far end turns with the crank.
    out.shaft((0.16, 0.09), STEEL, &along(0.95, height + 0.05), crank);
    out.put(Shape::cuboid(DVec3::new(0.02, 0.5, 0.5)), VEIL, along(0.38, height));
    out.put(Shape::cuboid(DVec3::new(0.02, 0.5, 0.5)), VEIL, along(0.82, height));
    out.shaft((0.4, 0.08), STEEL, &along(0.60, height - 0.20), output);
    // The parking brake's disc on the box's output, in its housing; and the brakes' two accumulators on the rail.
    out.shaft((0.03, 0.17), STEEL, &along(0.32, height - 0.27), output);
    f.block(out, [0.12, 0.12, 0.16], [0.32, height - 0.12, 0.0], IRON);
    for x in [0.75, 1.0] {
        out.put(Shape::Sphere { radius: Meters::new(0.075) }, IRON, f.at(DVec3::new(x, -0.40, 0.55), DQuat::IDENTITY));
    }
    // Back under the engine to the rear axle, and ahead to the pin between the frames.
    out.shaft((0.62, 0.045), STEEL, &along(0.10, height - 0.27), output);
    out.shaft((1.25, 0.045), STEEL, &along(1.45, height - 0.27), output);
}

/// The cooling fan's six blades.
fn fan(out: &mut Works, at: &Placed, spin: Spin) {
    out.shaft((0.08, 0.09), IRON, at, spin);
    let turned = at.rotation * DQuat::from_rotation_x(spin.angle);
    let whirl = at.rotation * DVec3::X * spin.rate;
    for k in 0..6u32 {
        let way = turned * DQuat::from_rotation_x(core::f64::consts::FRAC_PI_3 * f64::from(k));
        let p = at.position + way * (DVec3::Y * 0.21);
        let blade = way * DQuat::from_rotation_y(0.6);
        out.put(
            Shape::cuboid(DVec3::new(0.012, 0.26, 0.11)),
            STEEL,
            Placed::at(p).turned(blade).whirling_about(whirl, at.position),
        );
    }
}

/// The front frame with its tower and its axle, and the shaft that comes to it from the pin.
fn front(out: &mut Works, f: &Frame, output: Spin) {
    f.block(out, [1.3, 0.35, 0.7], [-0.45, -0.30, 0.0], YELLOW);
    for z in [-0.34, 0.34] {
        f.block(out, [0.75, 1.45, 0.07], [-0.25, 0.45, z], YELLOW);
    }
    out.put(rod(1.6, 0.17), IRON, f.at(DVec3::new(0.30, -0.24, 0.0), turned_across()));
    out.shaft((0.95, 0.045), STEEL, &f.at(DVec3::new(-0.72, -0.30, 0.0), DQuat::IDENTITY), output);
}

/// From along `x` to along `z`.
fn turned_across() -> DQuat {
    DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2)
}

/// A wheel: its tyre, its rim, the nuts on it and the lugs by which its turning shows.
fn wheel(out: &mut Works, world: &World, body: BodyId) {
    let (Some(f), Some(Shape::Box { half_extents: h })) = (Frame::of(world, body), world.shape(body)) else { return };
    let (r, wide) = (h.x, 2.0 * h.z);
    let across = turned_across();
    out.put(rod(wide, r - TALL), RUBBER, f.at(DVec3::ZERO, across));
    out.put(rod(1.02 * wide, 0.42 * r), YELLOW, f.at(DVec3::ZERO, across));
    let step = core::f64::consts::TAU / f64::from(LUGS);
    for k in 0..LUGS {
        let turn = DQuat::from_rotation_z(step * f64::from(k));
        // Slanted, one from either side.
        let side = if k % 2 == 0 { 1.0 } else { -1.0 };
        let p = turn * DVec3::new(0.0, r - 0.5 * TALL, side * 0.24 * wide);
        let slant = turn * DQuat::from_rotation_y(side * 0.5);
        out.put(Shape::cuboid(DVec3::new(0.09, TALL, 0.52 * wide)), RUBBER, f.at(p, slant));
        if k % 3 == 0 {
            let p = turn * (DVec3::Y * (0.24 * r));
            out.put(rod(1.08 * wide, 0.025), STEEL, f.at(p, across));
        }
    }
}

/// The bucket: its floor with the cutting edge, its back, its sides, and the soil in it, `share` full.
fn bucket(out: &mut Works, f: &Frame, share: f64) {
    let [long, tall, wide] = [1.15, 0.95, 2.7];
    f.block(out, [long, 0.04, wide], [0.0, -0.5 * tall, 0.0], YELLOW);
    f.block(out, [0.16, 0.05, 1.02 * wide], [0.5 * long, -0.5 * tall, 0.0], STEEL);
    f.block(out, [0.04, tall, wide], [-0.5 * long, 0.0, 0.0], YELLOW);
    for z in [-0.5 * wide, 0.5 * wide] {
        f.block(out, [0.75 * long, 0.8 * tall, 0.03], [-0.12 * long, -0.1 * tall, z], YELLOW);
    }
    let deep = tall * share.clamp(0.01, 1.05);
    let [run, breadth] = [0.88 * long, 0.97 * wide];
    let heap = Shape::cuboid(DVec3::new(run, 1.0, breadth));
    let at = f.at(DVec3::new(-0.04, 0.5 * (deep - tall) + 0.02, 0.0), DQuat::IDENTITY);
    out.put(heap, GRAVEL, at.scaled(DVec3::new(1.0, deep, 1.0).as_vec3()));
}

/// Two plates `long` along `f`'s x either side, `apart`, with the pins through them.
fn plates(out: &mut Works, f: &Frame, [long, tall, thick]: [f64; 3], apart: f64) {
    for z in [-0.5 * apart, 0.5 * apart] {
        f.block(out, [long, tall, thick], [0.0, 0.0, z], YELLOW);
    }
    for x in [-0.5, 0.5] {
        let at = f.at(DVec3::X * (x * (long - tall)), turned_across());
        out.put(rod(1.15 * apart, 0.05), STEEL, at);
    }
}

/// The steering wheel: a rim of eight pieces, two spokes and its column.
fn helm(out: &mut Works, f: &Frame) {
    for k in 0..8u32 {
        let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_4 * f64::from(k));
        let paint = if k == 0 { YELLOW } else { VEIL };
        out.put(Shape::cuboid(DVec3::new(0.035, 0.035, 0.17)), paint, f.at(turn * (DVec3::X * 0.19), turn));
    }
    f.block(out, [0.38, 0.02, 0.04], [0.0, 0.0, 0.0], IRON);
    out.put(rod(0.5, 0.03), IRON, f.at(DVec3::Y * -0.26, DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)));
}

/// A whole loader.
fn whole(world: &World, b: &Bodies, r: &Reading, speed: f64) -> Option<Vec<Bit>> {
    let mut out = Works::new(speed);
    let spins = r.turns.map(|(angle, rate)| Spin { angle, rate });
    rear(&mut out, &Frame::of(world, b.rear)?, spins);
    front(&mut out, &Frame::of(world, b.front)?, spins[1]);
    let axle = Frame::of(world, b.axle)?;
    out.put(rod(1.6, 0.17), IRON, axle.at(DVec3::ZERO, turned_across()));
    axle.block(&mut out, [0.35, 0.5, 0.5], [0.0, 0.0, 0.0], IRON);
    plates(&mut out, &Frame::of(world, b.arms)?, [2.8, 0.34, 0.07], 1.2);
    plates(&mut out, &Frame::of(world, b.crank)?, [1.85, 0.24, 0.05], 0.22);
    plates(&mut out, &Frame::of(world, b.link)?, [0.86, 0.12, 0.05], 0.16);
    bucket(&mut out, &Frame::of(world, b.bucket)?, r.load / FULL);
    helm(&mut out, &Frame::of(world, b.helm)?);
    for w in b.wheels {
        wheel(&mut out, world, w);
    }
    Some(out.bits)
}

/// Draws the bench's loaders.
pub(crate) fn show(lab: Res<Lab>, clock: Res<Time<Virtual>>, mut cast: Cast<Piece>) {
    let mut parts = Vec::new();
    if let Some(Cabs::Loaders(cabs)) = lab.cabs().filter(|_| lab.drawn) {
        let readings = cabs.readings();
        for (n, ((bodies, _), reading)) in cabs.bodies().zip(&readings).enumerate() {
            let bits = whole(&lab.site.world, &bodies, reading, clock.relative_speed_f64()).unwrap_or_default();
            parts.extend(bits.into_iter().enumerate().map(|(k, bit)| (Piece(n, k), bit.at, (bit.shape, bit.paint))));
        }
    }
    cast.show(parts, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}
