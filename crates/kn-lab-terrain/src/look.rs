//! How the bench's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and
//! moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Material, Pose, Shape, World};
use kn_shell::camera::Flyer;
use kn_shell::crawler::{Crawler, Part};
use kn_shell::{Cast, Haze, Paint, Placed};
use kn_stress::seen::{Crawling, Looks, Moving, Piece, Rod, Roll};
use kn_stress::terrain::benches::Bench;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::ParcelId;
use kn_units::Meters;

use crate::extent;
use crate::follow::{FRAME, Follow, eye};
use crate::loader;
use crate::palette;
use crate::sim::Lab;

#[cfg(test)]
mod tests;

/// How far a digger's bench is seen from at least, m.
const REACH: f64 = 13.0;
/// Parcels drawn at most.
const PARCELS: usize = 400;
/// Half how wide a crack between two pieces of paving is drawn, m.
const CRACK: f64 = 0.008;
/// A drawn parcel's side, m.
const GRAIN: f64 = 0.15;

/// A root's bark.
const BARK: [u8; 3] = [104, 78, 52];
/// A line's wire, and a spruce's needles.
const WIRE: [u8; 3] = [70, 72, 78];
const NEEDLES: [u8; 3] = [30, 72, 44];
/// A machine's bare steel, its panes and its rams' plungers.
const DARK: [u8; 3] = [72, 76, 82];
const PANE: [u8; 3] = [38, 52, 62];
const CHROME: [u8; 3] = [196, 200, 206];

/// What the bench draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A solver's body.
    Body(BodyId),
    /// One of the parts of a body made of several.
    Part(BodyId, usize),
    /// A part of a crawler's tracks, by its place in their list.
    Track(usize),
    /// A wheel that is no body, by its place in their list.
    Wheel(usize),
    /// A parcel of soil in flight.
    Parcel(ParcelId),
    /// A column of soil running down a hill, by its place in their list.
    Flow([usize; 2]),
    /// A root or a line, by its place in their list.
    Rod(usize),
    /// A part of a tree that is no body, by its place in their list.
    Tree(usize),
    /// A machine's panel, by its place in their list.
    Panel(usize),
    /// A part of a machine whose solver has only what it joins, by its place in their list.
    Piece(usize),
}

/// A material's paint: steel in a machine's yellow, anything lighter than rubber (a bench's light rigs) in grey, and a person's clothed limbs and boots, which are
/// rubber that slips more easily (`kn_couple_person`), in a work jacket's orange as in the person lab.
fn paint(material: &Material) -> Paint {
    let d = material.density.value();
    let own = Paint::of(material);
    if d > 7000.0 {
        own.coloured([214, 168, 46])
    } else if d <= 800.0 && *material != Material::WOOD {
        own.coloured([120, 124, 132])
    } else if (d - Material::RUBBER.density.value()).abs() < 200.0 && material.friction <= 0.7 {
        own.coloured([226, 120, 40])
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
        } else if let Some(([eye, at], _)) = lab.bench.looks() {
            flyer.aim(eye, at);
        } else if bodies.is_empty() {
            // Nothing but ground: what is drawn of it.
            let window = extent::window(&lab.site, None, [0.0; 2]).0;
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
    let Moving { wheels, tracks: crawling, flows, rods, trees, panels, pieces, clad } = lab.site.moving();
    // The sprockets are drawn as part of the tracks, and a loader by `loader`.
    let mut elsewhere: Vec<BodyId> = crawling.iter().flat_map(|c| c.sprockets.iter().copied()).collect();
    elsewhere.extend(loader::own(lab.cabs()));
    // And a body that pieces show whole.
    elsewhere.extend(clad);
    let bodies = world.bodies().filter(|b| !elsewhere.contains(b)).flat_map(|b| {
        let mut parts = drawn(world, b);
        // The solver's hull stands over the tracks as the whole undercarriage does, and would hide them: it is drawn
        // between them.
        if let Some(tracks) = crawling.iter().find(|c| c.hull == b) {
            parts.iter_mut().for_each(|(.., (shape, _))| *shape = slim(*shape, tracks.between()));
        }
        // Paving's pieces lie as they broke, face to face: each is drawn a crack's width smaller, so that it shows.
        if world.material(b).is_some_and(|m| m.density == Material::CONCRETE.density) {
            parts.iter_mut().for_each(|(.., (shape, _))| *shape = cracked(*shape));
        }
        parts
    });
    let cube = Shape::cuboid(DVec3::splat(GRAIN));
    let grain = Paint { rgb: soil(SoilKind::Loam), metal: false };
    let flying = lab.site.terrain().world().parcels().iter().take(PARCELS).map(|p| {
        let at = Placed::at(DVec3::from_array(p.position.map(Meters::value)));
        (Thing::Parcel(p.id), at, (cube, grain))
    });
    let tracks = crawling
        .iter()
        .flat_map(|c| tracks(world, c))
        .enumerate()
        .map(|(i, (at, shape, paint))| (Thing::Track(i), at, (shape, paint)));
    let tyre = Paint::of(&Material::RUBBER);
    let wheels = wheels.into_iter().enumerate().map(|(i, Roll { size: [radius, width], place, spin })| {
        let shape = Shape::Cylinder { radius: Meters::new(radius), half_length: Meters::new(0.5 * width) };
        (Thing::Wheel(i), Placed::of(&place).whirling(spin), (shape, tyre))
    });
    let unit = Shape::cuboid(DVec3::ONE);
    let flows = flows
        .into_iter()
        .map(|(which, at, size)| (Thing::Flow(which), Placed::of(&at).scaled(size.as_vec3()), (unit, grain)));
    let rods = rods.into_iter().enumerate().map(|(i, (rod, [a, b], width))| {
        let place = Pose::new(0.5 * (a + b), DQuat::from_rotation_arc(DVec3::X, (b - a).normalize_or(DVec3::X)));
        // A line is let out and hauled in: it is one length of itself, drawn as long as it is.
        let long = DVec3::new((b - a).length(), 1.0, 1.0);
        let [radius, half_length] = [0.5 * width, 0.5].map(Meters::new);
        let paint = match rod {
            Rod::Root => Paint { rgb: BARK, metal: false },
            Rod::Line => Paint { rgb: WIRE, metal: true },
        };
        (Thing::Rod(i), Placed::of(&place).scaled(long.as_vec3()), (Shape::Cylinder { radius, half_length }, paint))
    });
    let leaves = trees.into_iter().flatten().enumerate().map(|(i, (look, shape, pose))| {
        let rgb = if look.is_crown() { NEEDLES } else { BARK };
        (Thing::Tree(i), Placed::of(&pose), (shape, Paint { rgb, metal: false }))
    });
    let panels = panels
        .into_iter()
        .enumerate()
        .map(|(i, (size, pose, looks))| (Thing::Panel(i), Placed::of(&pose), (Shape::cuboid(size), dirtied(&looks))));
    let pieces = pieces.into_iter().enumerate().map(|(i, (what, size, pose))| {
        let at = Placed::of(&pose);
        match what {
            Piece::Soil(kind) => {
                let paint = Paint { rgb: soil(kind), metal: false };
                (Thing::Piece(i), at.scaled(size.as_vec3()), (unit, paint))
            }
            made => (Thing::Piece(i), at, built(made, size)),
        }
    });
    let laid = flying.chain(flows).chain(rods).chain(leaves).chain(panels).chain(pieces);
    cast.show(bodies.chain(tracks).chain(wheels).chain(laid), |(shape, paint), wardrobe| {
        Some(wardrobe.plain(shape, paint))
    });
}

/// A piece's shape and paint.
fn built(what: Piece, size: DVec3) -> (Shape, Paint) {
    let round = Shape::Cylinder { radius: Meters::new(0.5 * size.y), half_length: Meters::new(0.5 * size.x) };
    match what {
        Piece::Painted | Piece::Soil(_) => (Shape::cuboid(size), paint(&Material::STEEL)),
        Piece::Steel => (Shape::cuboid(size), Paint { rgb: DARK, metal: true }),
        Piece::Glass => (Shape::cuboid(size), Paint { rgb: PANE, metal: false }),
        Piece::Barrel => (round, Paint { rgb: DARK, metal: true }),
        Piece::Plunger => (round, Paint { rgb: CHROME, metal: true }),
    }
}

/// A panel's paint under what lies on it, by sixteenths.
fn dirtied(looks: &Looks) -> Paint {
    let hidden = 1.0 - (1.0 - looks.dust) * (1.0 - looks.mud);
    let steps = (0..16_u16).take_while(|k| f64::from(k + 1) <= 16.0 * hidden).fold(0, |_, k| k + 1);
    let mut rgb = Paint::of(&Material::ALUMINIUM).rgb;
    for (c, dirt) in rgb.iter_mut().zip(soil(SoilKind::Loam)) {
        *c = u8::try_from((u16::from(*c) * (16 - steps) + u16::from(dirt) * steps) / 16).unwrap_or(*c);
    }
    Paint { rgb, metal: false }
}

/// A hull's `shape`, `wide` across.
fn slim(shape: Shape, wide: f64) -> Shape {
    match shape {
        Shape::Box { half_extents: h } => Shape::cuboid(DVec3::new(2.0 * h.x, 2.0 * h.y, wide)),
        other => other,
    }
}

/// A piece of paving's `shape`, less [`CRACK`] on each of its sides.
fn cracked(shape: Shape) -> Shape {
    match shape {
        Shape::Box { half_extents: h } if h.min_element() > CRACK => {
            Shape::Box { half_extents: h - DVec3::splat(CRACK) }
        }
        other => other,
    }
}

/// Draws the dust in the bench's air.
pub(crate) fn dust(lab: Res<Lab>, mut haze: ResMut<Haze>) {
    haze.show(lab.site.dust());
}

/// The parts of a machine's tracks.
fn tracks(world: &World, on: &Crawling) -> Vec<Part> {
    let Crawling { run, radius, gauge, shoe, bottom, wheels, .. } = *on;
    let shape = Crawler { run, radius, gauge, shoe, bottom, wheels };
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
        None => vec![(Thing::Body(body), whole, (shape, paint))],
    }
}

/// A soil's colour.
fn soil(kind: SoilKind) -> [u8; 3] {
    let [r, g, b] = palette::soil(kind);
    let [r, g, b, _] = Srgba::rgb(r, g, b).to_u8_array();
    [r, g, b]
}
