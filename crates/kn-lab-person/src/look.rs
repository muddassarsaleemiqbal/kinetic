//! How the scene's bodies are drawn: each from the very shape the solver collides and weighs, coloured by its
//! material, and moved to where the solver has it every beat ([`Cast`]).

use bevy::prelude::*;
use kn_couple_person::occupant::Occupant;
use kn_couple_person::{BOOT, CLOTHED};
use kn_math::{DQuat, DVec3};
use kn_person::body::Segment;
use kn_physics::{BodyId, Material, Pose, Shape};
use kn_shell::camera::{Flyer, crowd};
use kn_shell::{Cast, Moment, Paint, Placed, Stage};
use kn_stress::person::{ICE, LaneKind, Print, Site, ToolPart, TramPart};
use std::collections::{HashMap, HashSet};

use crate::people::People;
use crate::sim::{LabRes, Overlay};

/// A boot's print, long and wide, m.
const SOLE: (f64, f64) = (0.30, 0.11);
/// The largest body framed when a scene opens, m³: the grounds and roads are left out.
const FRAMED: f64 = 2000.0;
/// How much of a street is framed each way, m.
const STREET: f64 = 14.0;
/// A scene wider than this, m, is seen where most of its bodies stand, that far round.
const SPREAD: f64 = 80.0;
const CROWD: f64 = 10.0;
/// A beat, s.
const BEAT: f64 = 1.0 / 60.0;

/// A material's paint; a person's clothed limbs and boots (rubber's density) in a work jacket's orange, and mud, snow and ice as they look, by how heavy they are.
fn paint(material: &Material) -> Paint {
    let own = Paint::of(material);
    let weighs = |density: f64| (material.density.value() - density).abs() < 1.0;
    let heavy = |lane: LaneKind| weighs(lane.ground().density.value());
    if weighs(ICE.density.value()) {
        own.coloured([176, 205, 222])
    } else if heavy(LaneKind::Snow) {
        own.coloured([232, 238, 245])
    } else if heavy(LaneKind::Mud) {
        own.coloured([104, 78, 54])
    } else if (material.density.value() - 1100.0).abs() < 200.0 && material.friction <= 0.7 {
        own.coloured([226, 120, 40])
    } else {
        own
    }
}

/// Frames a scene just built: the camera back and above the box its bodies span (the grounds and roads left out), or the
/// middle of a crowd's street, looking at its middle.
pub(crate) fn frame(mut lab: ResMut<LabRes>, mut camera: Query<&mut Flyer>) {
    let lab = &mut lab.0;
    let world = lab.site.world();
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    if let Some(tram) = lab.site.trams().next().and_then(|t| t.seen(world)) {
        // The street by the crowd's middle, not the tram at its far end.
        let middle = lab.site.observer().with_z(tram.position.z);
        (lo, hi) = (middle - DVec3::splat(STREET), middle + DVec3::splat(STREET));
    } else {
        let small = world.bodies().filter(|b| world.shape(*b).is_some_and(|s| s.volume().value() < FRAMED));
        let stand: Vec<DVec3> = small.filter_map(|b| world.pose(b)).map(|p| p.position).collect();
        for at in &stand {
            (lo, hi) = (lo.min(*at), hi.max(*at));
        }
        if (hi - lo).max_element() > SPREAD
            && let Some(most) = crowd(&stand, CROWD)
        {
            (lo, hi) = (most - DVec3::splat(CROWD), most + DVec3::splat(CROWD));
        }
        // A runner does not stay where they stand.
        for at in lab.site.athletes().into_iter().flat_map(kn_stress::person::Athletes::ground) {
            (lo, hi) = (lo.min(at), hi.max(at));
        }
    }
    if lo.x <= hi.x
        && let Ok(mut flyer) = camera.single_mut()
    {
        let (middle, size) = ((lo + hi) * 0.5, (hi - lo).max_element().max(5.0));
        flyer.aim(middle + DVec3::new(0.0, 0.6 * size, 1.1 * size), middle);
    }
    lab.drawn = true;
}

/// A part's colour.
const fn colour(part: ToolPart) -> [u8; 3] {
    match part {
        ToolPart::Hose => [34, 34, 38],
        ToolPart::Red => [196, 32, 30],
        ToolPart::Black => [22, 22, 26],
        ToolPart::Flame => [250, 138, 26],
        ToolPart::Powder => [226, 226, 214],
    }
}

/// Draws the scene's bodies where the solver has them: those put in since (a fallen worker's replacement, a crowd
/// person promoted) too, and none it no longer holds.
pub(crate) fn show(lab: Res<LabRes>, mut people: ResMut<People>, mut cast: Cast<Thing>) {
    let site = &lab.0.site;
    let world = site.world();
    let sit = seated(site);
    // What boots come to rest on in soft ground lies inside the ground that is seen.
    let under = site.walkers().filter_map(|w| w.mire()).map(|m| m.rest());
    let afar = people.see(site, BEAT);
    let hidden = afar.iter().flat_map(|d| d.bodies.iter().copied());
    let own: HashSet<BodyId> = site.cabs().flat_map(|c| bodies_of(&c.operator)).chain(under).chain(hidden).collect();
    let afar = afar.into_iter().flat_map(|d| {
        Segment::ALL.into_iter().zip(d.segments).map(move |(s, (shape, pose))| {
            let worn = paint(if s.is_foot() { &BOOT } else { &CLOTHED });
            (Thing::Afar(d.number, s.index()), Placed::of(&pose), (shape, worn))
        })
    });
    let rest = world.bodies().filter(|b| !own.contains(b)).filter_map(|b| {
        Some((Thing::Body(b), Placed::of(&world.pose(b)?), (world.shape(b)?, paint(&world.material(b)?))))
    });
    let parts = site.tools().map_or(Vec::new(), |t| t.parts(world));
    let mut count = [0; 5];
    let parts = parts.into_iter().map(|(part, shape, pose)| {
        let kind = [ToolPart::Hose, ToolPart::Red, ToolPart::Black, ToolPart::Flame, ToolPart::Powder];
        let slot = kind.iter().position(|k| *k == part).and_then(|k| count.get_mut(k));
        let n = slot.map_or(0, |n| core::mem::replace(n, *n + 1));
        (Thing::Part(part, n), Placed::of(&pose), (shape, Paint { rgb: colour(part), metal: false }))
    });
    let trams = site.trams().enumerate().flat_map(|(i, t)| {
        let look = |rgb, metal| Paint { rgb, metal };
        t.parts(world).into_iter().enumerate().map(move |(n, (part, shape, pose))| {
            let paint = match part {
                TramPart::Rail | TramPart::Wheel => look([120, 122, 126], true),
                TramPart::Window => look([34, 48, 58], false),
                TramPart::Bar => look([206, 178, 60], false),
            };
            (Thing::Tram(i, n), Placed::of(&pose), (shape, paint))
        })
    });
    cast.show(rest.chain(sit).chain(afar).chain(parts).chain(trams), |(shape, paint), wardrobe| {
        Some(wardrobe.plain(shape, paint))
    });
}

/// What the lab draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum Thing {
    /// A body of the world.
    Body(BodyId),
    /// A segment of the operator of the cab of that number, whether they are a block or whole just now.
    Seated(usize, usize),
    /// A segment of whoever is one body there, seen from afar, or was just now, of that number.
    Afar(usize, usize),
    /// A part of the tools that is no body, and which of its kind.
    Part(ToolPart, usize),
    /// A part of the tram of that number that is no body, and which.
    Tram(usize, usize),
}

/// An operator's bodies in the world: their block, or their segments.
fn bodies_of(operator: &Occupant) -> Vec<BodyId> {
    let whole = operator.whole().into_iter().flat_map(|p| Segment::ALL.into_iter().filter_map(|s| p.body(s)));
    operator.block().into_iter().chain(whole).collect()
}

/// The cabs' operators, segment by segment.
fn seated(site: &Site) -> Vec<(Thing, Placed, (Shape, Paint))> {
    let world = site.world();
    let mut out = Vec::new();
    for (i, cab) in site.cabs().enumerate() {
        let figure = cab.operator.figure(world);
        for (k, s) in Segment::ALL.into_iter().enumerate() {
            let worn = paint(if s.is_foot() { &BOOT } else { &CLOTHED });
            let part = match (&figure, cab.operator.whole()) {
                (Some(all), _) => all.get(s.index()).copied(),
                (None, Some(p)) => p.body(s).and_then(|b| Some((world.shape(b)?, world.pose(b)?))),
                (None, None) => None,
            };
            out.extend(part.map(|(shape, pose)| (Thing::Seated(i, k), Placed::of(&pose), (shape, worn))));
        }
    }
    out
}

/// A river's water.
#[derive(Component)]
pub(crate) struct River;

/// How far the water stands in from its channel's faces and under its bank's top, m: two faces in one place flicker.
const INSET: f64 = 0.01;

/// Puts in the water of the scene just built, seen through, and takes the last scene's out.
pub(crate) fn rivers(
    lab: Res<LabRes>,
    old: Query<Entity, With<River>>,
    mut commands: Commands,
    (mut meshes, mut materials): (ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>),
) {
    for e in &old {
        commands.entity(e).despawn();
    }
    for (middle, size) in lab.0.site.walkers().filter_map(|w| w.lane.water_box()) {
        let size = (size - DVec3::splat(2.0 * INSET)).as_vec3();
        let paint = StandardMaterial {
            base_color: Color::srgba(0.16, 0.36, 0.42, 0.55),
            perceptual_roughness: 0.1,
            alpha_mode: AlphaMode::Blend,
            ..default()
        };
        commands.spawn((
            Mesh3d(meshes.add(Cuboid::from_size(size))),
            MeshMaterial3d(materials.add(paint)),
            Placed::at(middle),
            River,
        ));
    }
}

/// How far a print's darker floor stands over the ground it is drawn on, m: under it nothing would show, in it two faces would flicker.
const OVER: f64 = 0.006;

/// Draws the prints that boots have left in soft ground, and takes away those let go of.
pub(crate) fn prints(
    lab: Res<LabRes>,
    mut drawn: Local<HashMap<[u64; 2], Entity>>,
    mut commands: Commands,
    (mut meshes, mut materials): (ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>),
) {
    let key = |p: &Print| [p.at.x.to_bits(), p.at.z.to_bits()];
    let left = || {
        lab.0
            .site
            .walkers()
            .filter_map(|w| Some((w.lane.kind, w.mire()?)))
            .flat_map(|(k, m)| m.prints().iter().map(move |p| (k, p)))
    };
    let now: HashSet<_> = left().map(|(_, p)| key(p)).collect();
    drawn.retain(|k, e| {
        let stays = now.contains(k);
        if !stays {
            commands.entity(*e).despawn();
        }
        stays
    });
    for (kind, print) in left() {
        drawn.entry(key(print)).or_insert_with(|| {
            let size = DVec3::new(SOLE.0, 0.04, SOLE.1);
            let turn = DQuat::from_rotation_arc(DVec3::X, print.way);
            let at = print.at + DVec3::Y * (OVER - 0.5 * size.y);
            let colour =
                if kind == LaneKind::Snow { Color::srgb(0.62, 0.68, 0.76) } else { Color::srgb(0.16, 0.11, 0.07) };
            let paint = StandardMaterial { base_color: colour, perceptual_roughness: 0.95, ..default() };
            let look = (Mesh3d(meshes.add(Cuboid::from_size(size.as_vec3()))), MeshMaterial3d(materials.add(paint)));
            commands.spawn((look, Placed::of(&Pose::new(at, turn)))).id()
        });
    }
}

/// A ring laid on the ground, or a line, drawn over the bench.
#[derive(Clone, Copy, Debug)]
struct Mark {
    /// The overlay it belongs to; none for what is always there.
    of: Option<Overlay>,
    /// Its ends; a ring's middle twice.
    ends: [DVec3; 2],
    /// A ring's radius, m.
    ring: Option<f32>,
    colour: Color,
}

/// The overlays' marks at the last two beats.
#[derive(Resource, Default)]
pub(crate) struct Marks {
    before: Vec<Mark>,
    now: Vec<Mark>,
}

/// The overlays: on balance, each full body's centre of mass on the ground (a white ring) and its capture point
/// (`x + v / ω`, ω = √(g / h), a yellow ring) joined by a line; on reach, a line from each worker's shoulders to their
/// hands. And, always, the cloth that a drive shaft has hold of.
pub(crate) fn mark(lab: Res<LabRes>, mut marks: ResMut<Marks>) {
    use kn_person::body::Joint;
    let marks = &mut *marks;
    core::mem::swap(&mut marks.before, &mut marks.now);
    marks.now.clear();
    let lab = &lab.0;
    let world = lab.site.world();
    let (white, yellow, cyan) = (Color::WHITE, Color::srgb(1.0, 0.85, 0.1), Color::srgb(0.3, 0.9, 1.0));
    for p in lab.site.persons() {
        let (c, v) = p.centre_of_mass(world);
        if let Some(feet) = p.ankles(world) {
            let h = (c.y - feet.y).max(0.3);
            let omega = kn_math::det::sqrt(9.806_65 / h);
            let ground = DVec3::new(c.x, feet.y - 0.08, c.z);
            let capture = ground + DVec3::new(v.x, 0.0, v.z) / omega;
            let of = Some(Overlay::Balance);
            marks.now.extend([
                Mark { of, ends: [ground; 2], ring: Some(0.05), colour: white },
                Mark { of, ends: [capture; 2], ring: Some(0.07), colour: yellow },
                Mark { of, ends: [ground, capture], ring: None, colour: yellow },
            ]);
        }
        for (shoulder, hand) in [(Joint::ShoulderLeft, Segment::HandLeft), (Joint::ShoulderRight, Segment::HandRight)] {
            let hand = p.body(hand).and_then(|b| world.pose(b)).map(|q| q.position);
            if let Some((s, h)) = p.anchor(world, shoulder).zip(hand) {
                marks.now.push(Mark { of: Some(Overlay::Reach), ends: [s, h], ring: None, colour: cyan });
            }
        }
    }
    for ends in lab.site.shafts().map(|s| s.strips(world)).unwrap_or_default() {
        marks.now.push(Mark { of: None, ends, ring: None, colour: Color::srgb(0.95, 0.45, 0.1) });
    }
}

/// Draws the marks of the overlay asked for, where they are at the picture's moment.
pub(crate) fn overlay(
    lab: Res<LabRes>,
    marks: Res<Marks>,
    (stage, moment): (Res<Stage>, Res<Moment>),
    mut gizmos: Gizmos,
) {
    let flat = Isometry3d::new(Vec3::ZERO, Quat::from_rotation_x(core::f32::consts::FRAC_PI_2));
    // Someone who came or went changes whose mark is whose: then they are drawn where they are.
    let before = if marks.before.len() == marks.now.len() { &marks.before } else { &marks.now };
    for (b, n) in before.iter().zip(&marks.now).filter(|(_, n)| n.of.is_none_or(|of| of == lab.0.overlay)) {
        let ([b0, b1], [n0, n1]) = (b.ends, n.ends);
        let (from, to) = (stage.point(moment.between(b0, n0)), stage.point(moment.between(b1, n1)));
        match n.ring {
            Some(radius) => {
                gizmos.circle(Isometry3d { translation: from.into(), ..flat }, radius, n.colour);
            }
            None => gizmos.line(from, to, n.colour),
        }
    }
}
