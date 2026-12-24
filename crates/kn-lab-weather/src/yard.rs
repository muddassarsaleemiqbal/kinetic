//! Bench 2's yard, drawn south of the map's centre far larger than life so it shows from the camera's height: four
//! pickups, two of them under a shed's sheet roof with its walls open or shut, a stretch of road, a bridge deck, a road under a canopy and one behind a wall. Each
//! top face is coloured by its temperature, as the temperature overlay colours the ground's air, and whitened by the
//! frost on it; the pointer on one reads it.

use bevy::prelude::*;
use kn_couple_weather::Battered;
use kn_geom::Shape;
use kn_impact::Pane;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::draw::f32_of;
use kn_shell::tip::hit_shape;
use kn_stress::weather::{Item, Post, Reads, Stands};

use crate::map::{ground, place, real};
use crate::overlay::{mix, temperature};
use crate::sim::Lab;

/// How far apart the things stand, their pads' width along and across the row, and how far over the relief, lab units.
const APART: f64 = 8.0;
const PAD: [f64; 2] = [6.0, 10.0];
const RAISE: f64 = 3.0;
/// How far south of the map's centre the row stands, clear of the panel.
const SOUTH: f64 = 16.0;
/// The hoarfrost a face is drawn white at, g/m².
const WHITE_OVER: f64 = 100.0;

/// A thing's top face, coloured by its temperature: its place in the yard's order.
#[derive(Component)]
pub(crate) struct Face(usize);

/// Everything of the yard's, taken away with the bench.
#[derive(Component)]
pub(crate) struct Prop;

/// The build the yard was drawn for.
#[derive(Default)]
pub(crate) struct Drawn(Option<u32>);

/// Where the yard's middle stands.
fn middle(lab: &Lab) -> DVec3 {
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    place(lab, half, half, ground(lab, half, half)) + DVec3::Y * RAISE
}

/// Where thing `n` stands: a row west to east.
pub(crate) fn at(lab: &Lab, n: usize) -> DVec3 {
    middle(lab) + DVec3::new((real(n) - 0.5 * (real(Item::ALL.len()) - 1.0)) * APART, 0.0, SOUTH)
}

/// A thing's faces: the size and the place over its pad of what its temperature colours.
const fn face(item: Item) -> (DVec3, DVec3) {
    match item {
        Item::Road | Item::Bridge | Item::Canopied | Item::Walled => {
            (DVec3::new(PAD[0], 0.4, PAD[1]), DVec3::new(0.0, 0.4, 0.0))
        }
        _ => (DVec3::new(2.4, 0.2, 2.6), DVec3::new(0.0, 2.7, -0.2)),
    }
}

/// What else a thing is made of: each part's size, its place over the pad and its colour with its opacity.
fn parts(item: Item) -> Vec<(DVec3, DVec3, [f32; 4])> {
    let paint = if item == Item::WhiteOut { [0.9, 0.9, 0.9, 1.0] } else { [0.05, 0.05, 0.06, 1.0] };
    let pad = (DVec3::new(PAD[0], 0.2, PAD[1]), DVec3::ZERO, [0.35, 0.35, 0.37, 1.0]);
    let steel = [0.6, 0.63, 0.66, 0.35];
    let pickup = vec![
        pad,
        (DVec3::new(2.6, 1.2, 6.6), DVec3::new(0.0, 1.0, 0.0), paint),
        (DVec3::new(2.3, 1.0, 2.6), DVec3::new(0.0, 2.1, -0.2), paint),
    ];
    let mut out = match item {
        Item::Road => vec![pad],
        Item::Canopied => vec![
            pad,
            (DVec3::new(PAD[0], 0.2, PAD[1]), DVec3::new(0.0, 4.6, 0.0), steel),
            (DVec3::new(0.3, 4.45, 0.3), DVec3::new(-2.6, 2.375, -4.5), [0.6, 0.63, 0.66, 1.0]),
            (DVec3::new(0.3, 4.45, 0.3), DVec3::new(2.6, 2.375, 4.5), [0.6, 0.63, 0.66, 1.0]),
        ],
        Item::Walled => {
            vec![
                pad,
                (DVec3::new(0.3, 4.4, PAD[1] + 1.0), DVec3::new(0.5 * PAD[0] + 0.2, 2.2, 0.0), [0.55, 0.4, 0.33, 1.0]),
            ]
        }
        Item::Bridge => [-1.0, 1.0]
            .map(|s| (DVec3::new(PAD[0], 2.0, 0.8), DVec3::new(0.0, -0.8, 3.6 * s), [0.5, 0.5, 0.48, 1.0]))
            .to_vec(),
        _ => pickup,
    };
    if matches!(item, Item::OpenShed | Item::ShutShed) {
        out.push((DVec3::new(PAD[0], 0.15, PAD[1]), DVec3::new(0.0, 4.6, 0.0), steel));
        for s in [-1.0, 1.0] {
            out.push((DVec3::new(0.1, 4.4, PAD[1]), DVec3::new(0.5 * PAD[0] * s, 2.3, 0.0), steel));
        }
    }
    if item == Item::ShutShed {
        for s in [-1.0, 1.0] {
            out.push((DVec3::new(PAD[0], 4.4, 0.1), DVec3::new(0.0, 2.3, 0.5 * PAD[1] * s), steel));
        }
    }
    out
}

/// Makes the yard when bench 2 is built, and takes it away with it.
pub(crate) fn build(
    mut commands: Commands,
    lab: Res<Lab>,
    mut drawn: Local<Drawn>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    props: Query<Entity, With<Prop>>,
) {
    if drawn.0 == Some(lab.build) {
        return;
    }
    drawn.0 = Some(lab.build);
    for entity in &props {
        commands.entity(entity).despawn();
    }
    if lab.storm.yard().is_none() {
        return;
    }
    let mut block = |size: DVec3, [r, g, b, a]: [f32; 4]| {
        let alpha_mode = if a < 1.0 { AlphaMode::Blend } else { AlphaMode::Opaque };
        let material = StandardMaterial { base_color: Color::srgba(r, g, b, a), unlit: true, alpha_mode, ..default() };
        (Mesh3d(meshes.add(Cuboid::from_size(size.as_vec3()))), MeshMaterial3d(materials.add(material)))
    };
    for (n, item) in Item::ALL.into_iter().enumerate() {
        let foot = at(&lab, n);
        for (size, up, colour) in parts(item) {
            commands.spawn((Prop, block(size, colour), Placed::at(foot + up)));
        }
        let (size, up) = face(item);
        commands.spawn((Prop, Face(n), block(size, [1.0; 4]), Placed::at(foot + up)));
    }
}

/// A face's colour: its temperature's, whitened by its frost and its ice.
fn colour(s: &Stands) -> Color {
    let [_, ice, frost] = s.wet;
    let white = f32_of(((ice + frost) / WHITE_OVER).clamp(0.0, 1.0));
    let [r, g, b] = mix(temperature(s.surface.to_celsius()), [0.97, 0.97, 1.0], white);
    Color::srgb(r, g, b)
}

/// Colours each face by what it reads now, where that has changed.
pub(crate) fn paint(
    lab: Res<Lab>,
    faces: Query<(&Face, &MeshMaterial3d<StandardMaterial>)>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let Some(yard) = lab.storm.yard() else { return };
    let now: Vec<Color> = yard.readings().map(|s| colour(&s)).collect();
    for (face, material) in &faces {
        if let Some(&c) = now.get(face.0)
            && materials.get(&material.0).is_some_and(|m| m.base_color != c)
            && let Some(mut m) = materials.get_mut(&material.0)
        {
            m.base_color = c;
        }
    }
}

/// What a thing reads, in words.
pub(crate) fn words(s: &Stands) -> String {
    let [water, ice, frost] = s.wet;
    let mut out = format!("{}: {:.1} °C", s.item.name(), s.surface.to_celsius());
    if let Some(cab) = s.cab {
        out.push_str(&format!(", {:.0} °C in its shut cab", cab.to_celsius()));
    }
    for (mass, what) in [(water, "water"), (ice, "ice"), (frost, "hoarfrost")] {
        if mass >= 1.0 {
            out.push_str(&format!(", {mass:.0} g/m² of {what}"));
        }
    }
    out
}

/// What hail has done to a pickup's top, in words.
pub(crate) fn battered(top: &Battered) -> String {
    let glass = match top.glass.pane {
        Pane::Intact => "windscreen whole",
        Pane::Cracked { .. } | Pane::Bowed { .. } => "windscreen cracked",
        Pane::Diced | Pane::Torn { .. } => "windscreen gone",
    };
    format!("{} dents, the deepest {:.1} mm, {glass}", top.dents, top.deepest.value() * 1e3)
}

/// The yard's distribution boards, in words.
pub(crate) fn boards(post: &Post) -> String {
    let one = |r: Reads| {
        let (door, state) = (if r.open { "" } else { ", door on" }, if r.on { "on" } else { "TRIPPED" });
        format!("{}{door} {state} ({:.0} mA)", r.way, r.leaked.value() * 1e3)
    };
    format!("site boards with their doors off, looking {}", post.readings().map(one).collect::<Vec<_>>().join("; "))
}

/// The reading of the thing under `ray`, on bench 2.
pub(crate) fn said(lab: &Lab, ray: (DVec3, DVec3)) -> Option<String> {
    let yard = lab.storm.yard()?;
    let whole = Shape::cuboid(DVec3::new(PAD[0], 5.0, PAD[1]));
    let hit = |n: usize| hit_shape(ray, whole, at(lab, n) + DVec3::Y * 2.3, DQuat::IDENTITY);
    let nearest = yard.readings().enumerate().filter_map(|(n, s)| Some((hit(n)?, s)));
    nearest.min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, s)| words(&s))
}
