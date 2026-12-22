//! How the bench's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and
//! moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::{BodyId, JointId, JointMotion, Material, Pose, Shape, World};
use kn_shell::camera::Flyer;
use kn_shell::crawler::{Crawler, Part};
use kn_shell::{Cast, Paint, Placed};
use kn_stress::machines::digger;
use kn_stress::terrain::benches::{self, Bench, Dials};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::ParcelId;
use kn_units::Meters;

use crate::extent;
use crate::follow::{FRAME, Follow, eye};
use crate::palette;
use crate::sim::Lab;

/// How far a digger's bench is seen from at least, m.
const REACH: f64 = 13.0;
/// Between a digger's chassis and its tracks, m.
const GAP: f64 = 0.05;
/// Parcels drawn at most.
const PARCELS: usize = 400;
/// A drawn parcel's side, m.
const GRAIN: f64 = 0.15;

/// What the bench draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A solver's body.
    Body(BodyId),
    /// One of the parts of a body made of several.
    Part(BodyId, usize),
    /// A part of a crawler's tracks, by its place in their list.
    Track(usize),
    /// A parcel of soil in flight.
    Parcel(ParcelId),
}

/// A material's paint: steel in a machine's yellow, and anything lighter than rubber (a bench's light rigs) in grey.
fn paint(material: &Material) -> Paint {
    let d = material.density.value();
    let own = Paint::of(material);
    if d > 7000.0 {
        own.coloured([214, 168, 46])
    } else if d <= 800.0 {
        own.coloured([120, 124, 132])
    } else {
        own
    }
}

/// Frames a bench just built: on bench 6, whose machines drive about their scene, the camera follows the first machine
/// (`follow`); elsewhere it stands back and above the box the bodies span (anything over 100 m across left out), looking
/// at its middle.
pub(crate) fn frame(mut lab: ResMut<Lab>, mut follow: ResMut<Follow>, mut camera: Query<&mut Flyer>) {
    if lab.drawn {
        return;
    }
    let world = &lab.site.world;
    let bodies: Vec<(BodyId, f64, DVec3)> = world
        .bodies()
        .filter_map(|b| Some((b, world.shape(b)?.volume().value(), world.material(b)?, world.pose(b)?)))
        .filter(|(_, volume, ..)| *volume < 1e6)
        .map(|(b, volume, m, pose)| (b, volume * m.density.value(), pose.position))
        .collect();
    let masses: Vec<(BodyId, f64)> = bodies.iter().map(|(b, mass, _)| (*b, *mass)).collect();
    follow.start(&masses, matches!(lab.bench, Bench::Monster(..)));
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    for (.., p) in &bodies {
        (lo, hi) = (lo.min(*p), hi.max(*p));
    }
    let subject = follow.subject().and_then(|b| world.pose(b)).map(|p| p.position);
    if let Ok(mut flyer) = camera.single_mut() {
        if let Some(p) = subject {
            flyer.aim(eye(p, FRAME), p);
        } else if bodies.is_empty() {
            // Nothing but ground: what is drawn of it.
            let window = extent::window(&lab.site, [0.0; 2]).0;
            let [x, z] = window.middle;
            let middle = DVec3::new(x, 0.0, z);
            flyer.aim(eye(middle, 0.6 * window.side), middle);
        } else if lo.x <= hi.x {
            // A digger's whole reach round it is in the picture, wherever its house is swung.
            let least = if lab.cabs().is_some() { REACH } else { 6.0 };
            let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().clamp(least, 120.0));
            flyer.aim(eye(middle, size), middle);
        }
    }
    lab.drawn = true;
}

/// Draws the bench's bodies, and the soil in flight as small cubes, the first [`PARCELS`] parcels, where they are.
pub(crate) fn show(lab: Res<Lab>, mut cast: Cast<Thing>) {
    let world = &lab.site.world;
    let crawling = crawling(&lab);
    // The sprockets are drawn as part of the tracks.
    let sprockets: Vec<BodyId> = crawling.iter().flat_map(|c| c.sprockets.iter().copied()).collect();
    // The solver's chassis stands over the tracks as the whole undercarriage does, and would hide them: it is drawn
    // between them.
    let hulls: Vec<BodyId> = crawling.iter().map(|c| c.hull).collect();
    let (spec, _) = digger::TRACKS;
    let between = 2.0 * (spec.gauge - GAP) - spec.plate.width.value();
    let slim = |shape: Shape| match shape {
        Shape::Box { half_extents: h } => Shape::cuboid(DVec3::new(2.0 * h.x, 2.0 * h.y, between)),
        other => other,
    };
    let bodies = world.bodies().filter(|b| !sprockets.contains(b)).flat_map(|b| {
        let mut parts = drawn(world, b);
        if hulls.contains(&b) {
            parts.iter_mut().for_each(|(.., (shape, _))| *shape = slim(*shape));
        }
        parts
    });
    let cube = Shape::cuboid(DVec3::splat(GRAIN));
    let grain = Paint { rgb: soil(), metal: false };
    let flying = lab.site.terrain().world().parcels().iter().take(PARCELS).map(|p| {
        let at = Placed::at(DVec3::from_array(p.position.map(Meters::value)));
        (Thing::Parcel(p.id), at, (cube, grain))
    });
    let tracks = crawling
        .iter()
        .flat_map(|c| tracks(world, c))
        .enumerate()
        .map(|(i, (at, shape, paint))| (Thing::Track(i), at, (shape, paint)));
    cast.show(bodies.chain(tracks).chain(flying), |(shape, paint), wardrobe| Some(wardrobe.plain(shape, paint)));
}

/// A machine on tracks: its hull and the hull's height, m, its sprockets, and how far they have turned, rad.
struct Crawling {
    hull: BodyId,
    high: f64,
    sprockets: Vec<BodyId>,
    turned: [f64; 2],
}

/// The bench's machines on tracks: its diggers, or its testers' crawlers.
fn crawling(lab: &Lab) -> Vec<Crawling> {
    let world = &lab.site.world;
    let frames = lab.cabs().into_iter().flat_map(|c| c.frames().iter().zip(c.readings()));
    let diggers = frames.map(|(f, r)| Crawling {
        hull: f.bodies.chassis,
        high: digger::TRACKS.1,
        sprockets: f.sprockets.to_vec(),
        turned: r.hubs,
    });
    let angle = |hub: Option<&JointId>| match hub.and_then(|h| world.joint_motion(*h)) {
        Some(JointMotion::Turning { angle, .. }) => angle.value(),
        _ => 0.0,
    };
    let testers = lab.dials().into_iter().flat_map(Dials::tracked).map(|t| Crawling {
        hull: t.hull,
        high: benches::TRACKS.1,
        sprockets: t.hubs.iter().filter_map(|h| Some(world.joint_bodies(*h)?.1)).collect(),
        turned: [angle(t.hubs.first()), angle(t.hubs.get(1))],
    });
    diggers.chain(testers).collect()
}

/// The parts of a machine's tracks.
fn tracks(world: &World, on: &Crawling) -> Vec<Part> {
    // The testers' tracks are the diggers' (`benches::TRACKS`).
    let (spec, _) = digger::TRACKS;
    let shape = Crawler {
        run: spec.run,
        radius: spec.radius,
        gauge: spec.gauge,
        shoe: [spec.plate.width.value(), spec.plate.pitch.value()],
        bottom: -0.5 * on.high - spec.drop,
        wheels: spec.stations,
    };
    world.pose(on.hull).map(|hull| shape.parts(&hull, on.turned)).unwrap_or_default()
}

/// What `body` is drawn as: its shape, or each of the parts it is made of at its own place.
fn drawn(world: &World, body: BodyId) -> Vec<(Thing, Placed, (Shape, Paint))> {
    let (Some(shape), Some(pose), Some(material)) = (world.shape(body), world.pose(body), world.material(body)) else {
        return Vec::new();
    };
    let rate = world.velocity(body).map_or(DVec3::ZERO, |v| v.1);
    let whole = Placed::of(&pose).whirling(rate);
    let part = |at: DVec3, turn| Placed::of(&pose.compose(&Pose::new(at, turn))).whirling_about(rate, pose.position);
    let paint = paint(&material);
    match world.parts(body) {
        _ if shape.volume().value() >= 1e6 => Vec::new(),
        Some(parts) => parts
            .list()
            .iter()
            .enumerate()
            .map(|(i, p)| (Thing::Part(body, i), part(p.at, p.turn), (p.shape, paint)))
            .collect(),
        None => {
            let mut parts = vec![(Thing::Body(body), whole, (shape, paint))];
            parts.extend(spoke(shape, &material).map(|s| (Thing::Part(body, 0), whole, s)));
            parts
        }
    }
}

/// The bar across a big rubber wheel's two faces: a plain cylinder looks the same however it is turned, and a test wheel
/// that slips has to be seen turning.
fn spoke(shape: Shape, material: &Material) -> Option<(Shape, Paint)> {
    let Shape::Cylinder { half_length, radius } = shape else { return None };
    let (half, r) = (half_length.value(), radius.value());
    let rubber = material.density == Material::RUBBER.density;
    let bar = Shape::cuboid(DVec3::new(2.0 * half + 0.02, 1.7 * r, 0.16 * r));
    (rubber && r > 0.5).then_some((bar, Paint { rgb: [214, 168, 46], metal: false }))
}

/// Loam's colour.
fn soil() -> [u8; 3] {
    let [r, g, b] = palette::soil(SoilKind::Loam);
    let [r, g, b, _] = Srgba::rgb(r, g, b).to_u8_array();
    [r, g, b]
}
