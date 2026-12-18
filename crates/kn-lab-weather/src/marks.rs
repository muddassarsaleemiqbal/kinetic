//! What is drawn over the map: the cranes' and the mast's gauges as red posts, made when the bench is built, and each
//! strike as a yellow bolt standing where it landed for half a second.

use bevy::prelude::*;

use crate::map::{ground, place};
use crate::sim::Lab;

/// A bolt's life, frames: half a second.
const BOLT_FRAMES: u32 = 30;
/// Bolts drawn at most at once.
const BOLTS: usize = 200;

/// A gauge's post.
#[derive(Component)]
pub(crate) struct Post;

/// A strike's bolt and the frames it has left.
#[derive(Component)]
pub(crate) struct Bolt(u32);

/// The marks' shapes and colours, and the build the posts were made for.
#[derive(Default)]
pub(crate) struct Kit {
    post: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    bolt: Option<(Handle<Mesh>, Handle<StandardMaterial>)>,
    build: Option<u32>,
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
        let at = foot + Vec3::Y * 0.75;
        commands.spawn((Post, Mesh3d(mesh.clone()), MeshMaterial3d(material.clone()), Transform::from_translation(at)));
    }
}

/// A bolt for each strike of the last frame; each bolt gone after its half second.
pub(crate) fn flashes(
    mut commands: Commands,
    lab: Res<Lab>,
    mut kit: Local<Kit>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut bolts: Query<(Entity, &mut Bolt)>,
) {
    let mut live = 0;
    for (entity, mut bolt) in &mut bolts {
        bolt.0 = bolt.0.saturating_sub(1);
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
            Transform::from_translation(foot + Vec3::Y * 2.0),
        ));
    }
}
