//! Bench 15's wheel loader, and bench 17's with the truck that it fills (`PLAN.md` §14.2): its frames open to the eye, with the engine's crank, rods and pistons, its fan, the pump on
//! its crank and the shafts from the box to both axles turning in them, its arms and its Z-bar as plates and its bucket as a shell with
//! the soil in it. The rams are drawn as the bodies they are (`look`); everything else is placed by the solver's own bodies and angles.

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Shape, World};
use kn_shell::works::hauler::{Hauler, Tray};
use kn_shell::works::{Bit, Held, IRON, STEEL, Spin, VEIL, Works, across, rod, six};
use kn_shell::{Cast, Dress, Leap, Paint};
use kn_stress::machines::loader::{Bodies, Reading};
use kn_stress::terrain::benches::Cabs;
use kn_stress::traction::bench::haul::{Panel, Parts};
use kn_units::Meters;

use crate::sim::Lab;

/// Its paint, and the glass and seat's dark.
const YELLOW: Paint = Paint { rgb: [222, 170, 40], metal: false };
const GRAVEL: Paint = Paint { rgb: [128, 120, 106], metal: false };
/// The six's bore, stroke and rod, m, and its cylinders' spacing; its crank's height and its rear end in the rear frame, from its middle.
const SIX: [f64; 4] = [0.107, 0.124, 0.192, 0.135];
const CRANK: [f64; 2] = [-0.95, -0.35];
/// The truck's place among the loaders.
const TRUCK: usize = 1_000;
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
            mains.into_iter().chain(b.wheels).chain(shafts.iter().copied()).collect::<Vec<_>>()
        })
        .chain(cabs.truck().into_iter().flat_map(|(p, ..)| {
            let frames = [p.front, p.rear, p.yoke, p.helm];
            frames
                .into_iter()
                .chain(p.bed.map(|b| b.body))
                .chain(p.links)
                .chain(p.wheels)
                .chain(p.shafts)
                .collect::<Vec<_>>()
        }))
        .collect()
}

/// `body` as it stands and turns.
fn held(world: &World, body: BodyId) -> Option<Held> {
    Some(Held { pose: world.pose(body)?, whirl: world.velocity(body)?.1 })
}

/// The rear frame: rails, counterweight, cab, engine, pump, fan, box and the shaft to the rear axle.
fn rear(out: &mut Works, f: &Held, [crank, output]: [Spin; 2]) {
    for z in [-0.42, 0.42] {
        out.block(f, [3.5, 0.32, 0.08], [0.0, -0.52, z], YELLOW);
    }
    out.block(f, [0.34, 0.95, 1.9], [-1.70, -0.10, 0.0], YELLOW);
    // The hood is only its roof, on four posts, so that the engine shows.
    out.block(f, [1.75, 0.05, 1.3], [-0.70, 0.78, 0.0], YELLOW);
    for (x, z) in [(-1.5, -0.6), (-1.5, 0.6), (0.12, -0.6), (0.12, 0.6)] {
        out.block(f, [0.06, 1.1, 0.06], [x, 0.22, z], IRON);
    }
    // The cab: floor, seat, its back, posts and roof.
    out.block(f, [1.35, 0.06, 1.4], [1.05, 0.36, 0.0], IRON);
    out.block(f, [0.5, 0.12, 0.5], [0.85, 0.62, 0.0], VEIL);
    out.block(f, [0.12, 0.6, 0.5], [0.60, 0.92, 0.0], VEIL);
    out.block(f, [1.45, 0.07, 1.5], [1.05, 2.02, 0.0], YELLOW);
    for (x, z) in [(0.42, -0.68), (0.42, 0.68), (1.68, -0.68), (1.68, 0.68)] {
        out.block(f, [0.07, 1.62, 0.07], [x, 1.2, z], YELLOW);
    }
    // The engine lies along the frame, its flywheel ahead, to the converter and the box; its fan behind it.
    let [behind, height] = CRANK;
    let along = |x: f64, y: f64| f.at(DVec3::new(x, y, 0.0), DQuat::IDENTITY);
    out.engine(&six(SIX), &along(behind + 0.45, height), crank);
    out.fan(&along(behind - 0.35, 0.05), crank.geared(1.1));
    let wheel = along(behind + 0.98, height);
    out.shaft((0.07, 0.21), IRON, &wheel, crank);
    // The pump on the box's far end turns with the crank.
    out.shaft((0.16, 0.09), STEEL, &along(0.95, height + 0.05), crank);
    out.put(Shape::cuboid(DVec3::new(0.02, 0.48, 0.48)), VEIL, along(0.38, height));
    out.put(Shape::cuboid(DVec3::new(0.02, 0.48, 0.48)), VEIL, along(0.82, height));
    out.shaft((0.4, 0.08), STEEL, &along(0.60, height - 0.20), output);
    // The parking brake's disc on the box's output, in its housing; and the brakes' two accumulators on the rail.
    out.shaft((0.03, 0.17), STEEL, &along(0.32, height - 0.27), output);
    out.block(f, [0.12, 0.12, 0.16], [0.32, height - 0.12, 0.0], IRON);
    for x in [0.75, 1.0] {
        out.put(Shape::Sphere { radius: Meters::new(0.075) }, IRON, f.at(DVec3::new(x, -0.40, 0.55), DQuat::IDENTITY));
    }
    // Back under the engine to the rear axle, and ahead to the pin between the frames.
    out.shaft((0.62, 0.045), STEEL, &along(0.10, height - 0.27), output);
    out.shaft((1.25, 0.045), STEEL, &along(1.45, height - 0.27), output);
}

/// The front frame with its tower and its axle, and the shaft that comes to it from the pin.
fn front(out: &mut Works, f: &Held, output: Spin) {
    out.block(f, [1.3, 0.35, 0.7], [-0.45, -0.30, 0.0], YELLOW);
    for z in [-0.34, 0.34] {
        out.block(f, [0.75, 1.45, 0.07], [-0.25, 0.45, z], YELLOW);
    }
    out.put(rod(1.6, 0.17), IRON, f.at(DVec3::new(0.30, -0.24, 0.0), across()));
    out.shaft((0.95, 0.045), STEEL, &f.at(DVec3::new(-0.72, -0.30, 0.0), DQuat::IDENTITY), output);
}

/// A wheel: its tyre, its rim, the nuts on it and the lugs by which its turning shows.
fn wheel(out: &mut Works, world: &World, body: BodyId) {
    if let (Some(on), Some(Shape::Box { half_extents: h })) = (held(world, body), world.shape(body)) {
        out.lugged(&on, [h.x, 2.0 * h.z], YELLOW);
    }
}

/// The bucket: its floor with the cutting edge, its back, its sides, and the soil in it, `share` full.
fn bucket(out: &mut Works, f: &Held, share: f64) {
    let [long, tall, wide] = [1.15, 0.95, 2.7];
    out.block(f, [long, 0.04, wide], [0.0, -0.5 * tall, 0.0], YELLOW);
    out.block(f, [0.16, 0.05, 1.02 * wide], [0.5 * long, -0.5 * tall, 0.0], STEEL);
    out.block(f, [0.04, tall, wide], [-0.5 * long, 0.0, 0.0], YELLOW);
    for z in [-0.5 * wide, 0.5 * wide] {
        out.block(f, [0.75 * long, 0.8 * tall, 0.03], [-0.12 * long, -0.1 * tall, z], YELLOW);
    }
    let deep = tall * share.clamp(0.01, 1.05);
    let [run, breadth] = [0.88 * long, 0.97 * wide];
    let heap = Shape::cuboid(DVec3::new(run, 1.0, breadth));
    let at = f.at(DVec3::new(-0.04, 0.5 * (deep - tall) + 0.02, 0.0), DQuat::IDENTITY);
    out.put(heap, GRAVEL, at.scaled(DVec3::new(1.0, deep, 1.0).as_vec3()));
}

/// Two plates `long` along `f`'s x either side, `apart`, with the pins through them.
fn plates(out: &mut Works, f: &Held, [long, tall, thick]: [f64; 3], apart: f64) {
    for z in [-0.5 * apart, 0.5 * apart] {
        out.block(f, [long, tall, thick], [0.0, 0.0, z], YELLOW);
    }
    for x in [-0.5, 0.5] {
        let at = f.at(DVec3::X * (x * (long - tall)), across());
        out.put(rod(1.15 * apart, 0.05), STEEL, at);
    }
}

/// A whole loader.
fn whole(world: &World, b: &Bodies, r: &Reading, speed: f64) -> Option<Vec<Bit>> {
    let mut out = Works::new(speed);
    let spins = r.turns.map(|(angle, rate)| Spin { angle, rate });
    rear(&mut out, &held(world, b.rear)?, spins);
    front(&mut out, &held(world, b.front)?, spins[1]);
    let axle = held(world, b.axle)?;
    out.put(rod(1.6, 0.17), IRON, axle.at(DVec3::ZERO, across()));
    out.block(&axle, [0.35, 0.5, 0.5], [0.0, 0.0, 0.0], IRON);
    plates(&mut out, &held(world, b.arms)?, [2.8, 0.34, 0.07], 1.2);
    plates(&mut out, &held(world, b.crank)?, [1.85, 0.24, 0.05], 0.22);
    plates(&mut out, &held(world, b.link)?, [0.86, 0.12, 0.05], 0.16);
    bucket(&mut out, &held(world, b.bucket)?, r.load / FULL);
    out.helm(&held(world, b.helm)?, YELLOW);
    for w in b.wheels {
        wheel(&mut out, world, w);
    }
    Some(out.bits)
}

/// Bench 17's truck as its bodies stand and its shafts turn.
fn truck(world: &World, p: &Parts, panel: &Panel) -> Option<Hauler> {
    let half = |body: BodyId| match world.shape(body) {
        Some(Shape::Box { half_extents }) => Some(half_extents),
        _ => None,
    };
    let held = |body: BodyId| held(world, body);
    let tray = p.bed.and_then(|t| Some(Tray { on: held(t.body)?, edge: t.edge, size: t.size, load: t.load }));
    Some(Hauler {
        frames: [held(p.front)?, held(p.rear)?, held(p.yoke)?, held(p.helm)?],
        links: p.links.iter().filter_map(|&b| Some((held(b)?, half(b)?))).collect(),
        wheels: p.wheels.iter().filter_map(|&b| half(b).and_then(|h| Some((held(b)?, [h.x, 2.0 * h.z])))).collect(),
        turns: panel.turns.map(|(angle, rate)| Spin { angle, rate }),
        tray,
    })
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
    if let Some(Cabs::Loaders(cabs)) = lab.cabs().filter(|_| lab.drawn)
        && let Some((p, panel, _)) = cabs.truck()
        && let Some(truck) = truck(&lab.site.world, &p, &panel)
    {
        let bits = truck.bits(clock.relative_speed_f64());
        parts.extend(bits.into_iter().enumerate().map(|(k, bit)| (Piece(TRUCK, k), bit.at, (bit.shape, bit.paint))));
    }
    cast.show(parts, |(shape, paint), wardrobe| {
        let mesh = wardrobe.shape(shape);
        Some(Dress { mesh, paint: wardrobe.paint(paint), mark: None, leap: Leap::default() })
    });
}
