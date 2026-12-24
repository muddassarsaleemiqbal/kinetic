//! What is drawn over the map: the town's power lines as pale bars and the cranes' and the mast's gauges as red posts,
//! made when the bench is built, and each strike as a yellow bolt standing where it landed for half a second.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_shell::draw::f32_of;
use kn_weather_lightning::{Target, TargetKind};

use crate::map::{ground, place};
use crate::sim::Lab;

/// A bolt's life, frames in which the storm goes on: half a second.
const BOLT_FRAMES: u32 = 30;
/// Bolts drawn at most at once.
const BOLTS: usize = 200;

/// A gauge's post.
#[derive(Component)]
pub(crate) struct Post;

/// A power line, one feeder's spans as one bar.
#[derive(Component)]
pub(crate) struct PowerLine;

/// A span's length, m (`kn_stress`'s town: its grid's cable runs 30 m a bus), and a line's bar's thickness, lab units.
const SPAN: f64 = 30.0;
const LINE_WIDTH: f32 = 0.09;

/// A strike's bolt and the frames it has left.
#[derive(Component)]
pub(crate) struct Bolt(u32);

/// The marks' shapes and colours, and the build the posts were made for.
#[derive(Default)]
pub(crate) struct Kit {
    post: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    line: Option<Handle<StandardMaterial>>,
    bolt: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    build: Option<u32>,
    /// The clock and the strikes' count the bolts were last drawn for, so a paused bench draws them once.
    seen: Option<(f64, usize)>,
}

/// A shape and its glowing colour.
fn shape(
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
    size: Vec3,
    colour: Color,
) -> (Handle<Mesh>, Handle<StandardMaterial>) {
    let material = StandardMaterial { base_color: colour, unlit: true, ..default() };
    (meshes.add(Cuboid::from_size(size)), materials.add(material))
}

/// The gauges' posts, made again when the bench is built.
pub(crate) fn gauges(
    mut commands: Commands,
    lab: Res<Lab>,
    mut kit: Local<Kit>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    posts: Query<Entity, With<Post>>,
) {
    if kit.build == Some(lab.build) {
        return;
    }
    kit.build = Some(lab.build);
    for entity in &posts {
        commands.entity(entity).despawn();
    }
    let (mesh, material) = kit
        .post
        .get_or_insert_with(|| {
            shape(&mut meshes, &mut materials, Vec3::new(0.25, 1.5, 0.25), Color::srgb(0.95, 0.2, 0.15))
        })
        .clone();
    for (gauge, _) in lab.storm.gauges() {
        let (east, north) = (gauge.at.0.value(), gauge.at.1.value());
        let foot = place(&lab, east, north, ground(&lab, east, north));
        let at = foot + DVec3::Y * 0.75;
        commands.spawn((Post, Mesh3d(mesh.clone()), MeshMaterial3d(material.clone()), Placed::at(at)));
    }
}

/// The town's feeders, each a run of spans on one row (west to east), as (west end, east end, north, top), m.
fn feeders(targets: &[Target]) -> Vec<(f64, f64, f64, f64)> {
    let mut out: Vec<(f64, f64, f64, f64)> = Vec::new();
    for t in targets.iter().filter(|t| t.kind == TargetKind::Line) {
        let (east, north, top) = (t.east.value(), t.north.value(), t.top.value());
        match out.last_mut() {
            Some(run) if (run.2 - north).abs() < 1e-6 && (east - run.1 - SPAN).abs() < 1.0 => run.1 = east,
            _ => out.push((east, east, north, top)),
        }
    }
    out
}

/// The town's power lines, made again when the bench is built: one bar along each feeder at its conductors' height.
pub(crate) fn lines(
    mut commands: Commands,
    lab: Res<Lab>,
    mut kit: Local<Kit>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    drawn: Query<Entity, With<PowerLine>>,
) {
    if kit.build == Some(lab.build) {
        return;
    }
    kit.build = Some(lab.build);
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    let material = kit
        .line
        .get_or_insert_with(|| {
            materials.add(StandardMaterial { base_color: Color::srgb(0.75, 0.9, 1.0), unlit: true, ..default() })
        })
        .clone();
    for (west, east, north, top) in feeders(lab.storm.targets()) {
        let (from, to) = (west - SPAN / 2.0, east + SPAN / 2.0);
        let middle = 0.5 * (from + to);
        let at = place(&lab, middle, north, top);
        let length = f32_of(place(&lab, to, north, top).x - place(&lab, from, north, top).x);
        let bar = meshes.add(Cuboid::new(length.max(LINE_WIDTH), LINE_WIDTH, LINE_WIDTH));
        commands.spawn((
            PowerLine,
            Mesh3d(bar),
            MeshMaterial3d(material.clone()),
            Placed::at(at + DVec3::Y * f64::from(LINE_WIDTH)),
        ));
    }
}

/// A bolt for each strike of the last frame; each bolt gone after its half second, or when the bench is built again. While the
/// storm stands still they stand with it.
pub(crate) fn flashes(
    mut commands: Commands,
    lab: Res<Lab>,
    mut kit: Local<Kit>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut bolts: Query<(Entity, &mut Bolt)>,
) {
    let mut live = 0;
    let anew = kit.build.replace(lab.build) != Some(lab.build);
    let now = (lab.storm.now().value(), lab.storm.struck().len());
    if kit.seen == Some(now) && !anew {
        return;
    }
    kit.seen = Some(now);
    for (entity, mut bolt) in &mut bolts {
        bolt.0 = if anew { 0 } else { bolt.0.saturating_sub(1) };
        if bolt.0 == 0 {
            commands.entity(entity).despawn();
        } else {
            live += 1;
        }
    }
    let (mesh, material) = kit
        .bolt
        .get_or_insert_with(|| {
            shape(&mut meshes, &mut materials, Vec3::new(0.15, 4.0, 0.15), Color::srgb(1.0, 0.95, 0.3))
        })
        .clone();
    for strike in lab.storm.struck().iter().take(BOLTS.saturating_sub(live)) {
        let p = strike.landed;
        let foot = place(&lab, p.east.value(), p.north.value(), p.height.value());
        commands.spawn((
            Bolt(BOLT_FRAMES),
            Mesh3d(mesh.clone()),
            MeshMaterial3d(material.clone()),
            Placed::at(foot + DVec3::Y * 2.0),
        ));
    }
}
