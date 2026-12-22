//! Bench 5's mast yard, drawn south of the town, clear of the panel, at a seventh of a map unit a metre: the two masts, each with its shed,
//! the crane between them, the two petrol tanks, which burn once a flash lights them, the two people, and, once a round of strokes has come down, each stroke as a yellow bar from where its
//! leader hung to what it went to, with the edge of the shelter the rolling sphere leaves each mast as a row of dots.
//! The pointer on a thing reads what the last round did to it.

use bevy::prelude::*;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::tip::hit_shape;
use kn_stress::weather::{MAST, MastYard, PEOPLE, Struck, Thing};
use kn_weather_lightning::Harm;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// Lab units a metre, how far south of the map's centre the yard lies and how far over the relief under it.
const SCALE: f64 = 0.14;
const SOUTH: f64 = 32.0;
const RAISE: f64 = 3.0;
/// The yard's middle and its length along it, m.
const MIDDLE: f64 = 130.0;
const LONG: f64 = 700.0;
/// Dots along each side of a mast's shelter.
const DOTS: u32 = 16;

/// Everything of the yard's, taken away with the bench.
#[derive(Component)]
pub(crate) struct Prop;

/// What a round leaves, taken away at the next.
#[derive(Component)]
pub(crate) struct Mark;

/// The build the yard was drawn for, and the round.
#[derive(Default)]
pub(crate) struct Drawn {
    build: Option<u32>,
    round: Option<usize>,
}

/// Where the point `along` the yard and `up` over its ground is drawn, both in metres.
fn at(lab: &Lab, along: f64, up: f64) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let foot = place(lab, half, half, ground(lab, half, half));
    foot + DVec3::new((along - MIDDLE) * SCALE, RAISE + up * SCALE, SOUTH)
}

/// A thing's size, m, and its colour.
const fn looks(thing: Thing) -> (DVec3, [f32; 3]) {
    match thing {
        Thing::Mast(_) => (DVec3::new(2.0, MAST, 2.0), [0.75, 0.78, 0.82]),
        Thing::Shed(_) => (DVec3::new(20.0, thing.stands().1, 15.0), [0.45, 0.5, 0.55]),
        Thing::Tank { .. } => (DVec3::new(9.0, thing.stands().1, 9.0), [0.8, 0.82, 0.78]),
        Thing::Crane | Thing::Open => (DVec3::new(3.0, thing.stands().1, 3.0), [0.95, 0.6, 0.1]),
    }
}

/// Draws the yard when bench 5 is built and each round's strokes when it comes down.
pub(crate) fn draw(
    mut commands: Commands,
    lab: Res<Lab>,
    mut drawn: Local<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    (props, marks): (Query<Entity, With<Prop>>, Query<Entity, With<Mark>>),
) {
    let round = lab.masts.as_ref().map(MastYard::rounds);
    let (built, struck) = (drawn.build != Some(lab.build), drawn.round != round);
    if !built && !struck {
        return;
    }
    *drawn = Drawn { build: Some(lab.build), round };
    for entity in &marks {
        commands.entity(entity).despawn();
    }
    let mut block = |size: DVec3, [r, g, b]: [f32; 3]| {
        let material = StandardMaterial { base_color: Color::srgb(r, g, b), unlit: true, ..default() };
        (Mesh3d(meshes.add(Cuboid::from_size((size * SCALE).as_vec3()))), MeshMaterial3d(materials.add(material)))
    };
    if built {
        for entity in &props {
            commands.entity(entity).despawn();
        }
    }
    let Some(yard) = &lab.masts else { return };
    if built {
        let slab = block(DVec3::new(LONG, 1.0, 40.0), [0.3, 0.32, 0.26]);
        commands.spawn((Prop, slab, Placed::at(at(&lab, MIDDLE, -0.6))));
        for thing in Thing::TALL {
            let (size, colour) = looks(thing);
            let (along, _) = thing.stands();
            commands.spawn((Prop, block(size, colour), Placed::at(at(&lab, along, 0.5 * size.y))));
        }
        for away in PEOPLE {
            let along = Thing::Open.stands().0 + away;
            let person = block(DVec3::new(1.5, 1.8, 1.5), [0.95, 0.55, 0.35]);
            commands.spawn((Prop, person, Placed::at(at(&lab, along, 0.9))));
        }
    }
    if yard.struck().is_empty() {
        return;
    }
    let sphere = yard.stroke().striking_distance().value();
    for s in yard.struck() {
        // The leader hangs over what it came down over, a sphere's radius from what it goes to.
        let ((over, _), (along, top)) = (s.over.stands(), s.went.stands());
        let (dx, reach) = (along - over, (sphere * sphere - (along - over) * (along - over)).max(0.0));
        let up = kn_math::det::sqrt(reach);
        let middle = Placed {
            rotation: DQuat::from_rotation_arc(DVec3::Y, DVec3::new(dx, -up, 0.0).normalize_or(DVec3::Y)),
            ..Placed::at(at(&lab, over + 0.5 * dx, top + 0.5 * up))
        };
        commands.spawn((Mark, block(DVec3::new(0.8, sphere, 0.8), [1.0, 0.95, 0.3]), middle));
    }
    for s in yard.struck().iter().filter(|s| s.burnt.is_some_and(|(_, lit)| lit)) {
        let (along, top) = s.went.stands();
        let flame = block(DVec3::new(6.0, 12.0, 6.0), [1.0, 0.45, 0.1]);
        commands.spawn((Mark, flame, Placed::at(at(&lab, along, top + 6.0))));
    }
    let wide = yard.shelter().value();
    for mast in Thing::TALL.into_iter().filter(|t| matches!(t, Thing::Mast(_))) {
        for k in 0..DOTS {
            let x = wide * (f64::from(k) + 0.5) / f64::from(DOTS);
            let up = sphere - kn_math::det::sqrt((sphere * sphere - (wide - x) * (wide - x)).max(0.0));
            for side in [-1.0, 1.0] {
                let spot = Placed::at(at(&lab, mast.stands().0 + side * x, up + 0.6));
                commands.spawn((Mark, block(DVec3::splat(1.6), [0.4, 0.95, 0.6]), spot));
            }
        }
    }
}

/// What a stroke did, in words.
pub(crate) fn words(s: &Struck) -> String {
    if let Some([near, far]) = &s.shocks {
        let of = |harm: Harm| match harm {
            Harm::Felt => "feels it",
            Harm::Falls => "falls",
            Harm::Heart => "may die",
        };
        let [close, off] = PEOPLE;
        return format!(
            "open ground: {close:.0} m off a pace takes {:.1} kV and a person {}, {off:.0} m off {:.1} kV and one {}",
            near.across.value() * 1e-3,
            of(near.harm()),
            far.across.value() * 1e-3,
            of(far.harm()),
        );
    }
    if let Some((hole, lit)) = &s.burnt {
        let Some(hole) = hole else { return format!("{}: its roof holds", s.went.name()) };
        let lit = if *lit { ", lights the vapour" } else { "" };
        return format!("{}: burns a {:.0} mm² hole through its roof{lit}", s.went.name(), hole.value() * 1e6);
    }
    let Some((rod, rise)) = &s.rise else { return format!("over {}: went to {}", s.over.name(), s.went.name()) };
    format!(
        "over {}: went to {}; its rod {:.1} ohm, foot up {:.2} MV, top {:.2} MV{}",
        s.over.name(),
        s.went.name(),
        rod.value(),
        rise.foot.value() * 1e-6,
        rise.top.value() * 1e-6,
        if rise.backflash { ", flashes over to an 11 kV service" } else { "" },
    )
}

/// The reading of the thing under `ray`, on bench 5.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let yard = lab.masts.as_ref()?;
    let hit = |thing: Thing| {
        let (size, _) = looks(thing);
        let size = size + DVec3::new(2.0, 0.0, 2.0);
        hit_shape(ray, Shape::cuboid(size * SCALE), at(lab, thing.stands().0, 0.5 * size.y), DQuat::IDENTITY)
    };
    let nearest = Thing::TALL.into_iter().filter_map(|t| Some((hit(t)?, t)));
    let (_, thing) = nearest.min_by(|a, b| a.0.total_cmp(&b.0))?;
    let last = yard.struck().iter().find(|s| s.went == thing).map(words);
    let quiet = if yard.struck().is_empty() { "no stroke yet (M)" } else { "the last round left it alone" };
    Some(last.unwrap_or_else(|| format!("{}: {quiet}", thing.name())))
}
