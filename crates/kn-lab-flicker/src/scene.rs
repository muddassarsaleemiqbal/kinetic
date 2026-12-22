//! The bench: what stands on it, and what moves while it is not held.

use bevy::prelude::*;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::camera::Flyer;

use crate::benches::Fault;
use crate::faults;

/// Beats between two makings of the ground patch.
pub(crate) const EVERY: u32 = 30;
/// One beat in this many the planted crate is drawn aside.
const JUMP: u32 = 40;

/// The bench on show and how many beats it has run.
#[derive(Resource)]
pub(crate) struct Bench {
    pub(crate) fault: Fault,
    pub(crate) frames: u32,
    build: bool,
}

impl Default for Bench {
    fn default() -> Self {
        Self { fault: Fault::None, frames: 0, build: true }
    }
}

/// Anything the bench drew.
#[derive(Component)]
pub(crate) struct Drawn;

/// The crate that drives to and fro.
#[derive(Component)]
pub(crate) struct Crate;

/// The wheel that turns.
#[derive(Component)]
pub(crate) struct Wheel;

/// The patch of ground made again every [`EVERY`] beats.
#[derive(Component)]
pub(crate) struct Patch;

/// The sun and a sky.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.insert_resource(GlobalAmbientLight { brightness: 480.0, ..default() });
    commands.spawn((
        DirectionalLight { illuminance: 72_000.0, shadow_maps_enabled: false, ..default() },
        Transform::from_xyz(8.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// The number keys show a bench afresh.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut bench: ResMut<Bench>) {
    let digits = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4, KeyCode::Digit5, KeyCode::Digit6];
    for (key, fault) in digits.into_iter().zip(Fault::ALL) {
        if keys.just_pressed(key) {
            *bench = Bench { fault, ..Bench::default() };
        }
    }
}

/// Where the ground patch lies.
pub(crate) fn patch_place() -> Placed {
    Placed::at(DVec3::new(-2.5, 0.02, 1.0))
}

/// Builds the bench asked for, clearing the last.
pub(crate) fn build(
    mut commands: Commands,
    mut bench: ResMut<Bench>,
    drawn: Query<Entity, With<Drawn>>,
    mut camera: Query<&mut Flyer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    if !bench.build {
        return;
    }
    bench.build = false;
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    for mut flyer in &mut camera {
        flyer.aim(DVec3::new(0.0, 2.5, 8.0), DVec3::new(0.0, 0.6, 0.0));
    }
    let mut paint = |rgb: [f32; 3]| {
        let [r, g, b] = rgb;
        materials.add(StandardMaterial { base_color: Color::srgb(r, g, b), perceptual_roughness: 0.8, ..default() })
    };
    let mut put = |size: Vec3, at: DVec3, rgb: [f32; 3]| {
        commands
            .spawn((Drawn, Mesh3d(meshes.add(Cuboid::from_size(size))), MeshMaterial3d(paint(rgb)), Placed::at(at)))
            .id()
    };
    put(Vec3::new(60.0, 0.2, 60.0), DVec3::new(0.0, -0.1, 0.0), [0.42, 0.45, 0.4]);
    put(Vec3::ONE, DVec3::new(-1.0, 0.5, -1.0), [0.85, 0.62, 0.12]);
    put(Vec3::new(2.0, 1.4, 0.4), DVec3::new(2.4, 0.7, -2.0), [0.75, 0.3, 0.25]);
    for (k, x) in (0u8..).zip([-6.0, -4.5, -3.0, 3.5, 5.0, 6.5]) {
        let grey = 0.15 + 0.1 * f32::from(k);
        put(Vec3::new(0.06, 2.0, 0.06), DVec3::new(x, 1.0, -5.0), [grey; 3]);
    }
    let crated = put(Vec3::new(1.0, 0.6, 0.7), DVec3::new(0.0, 0.3, 1.5), [0.3, 0.45, 0.7]);
    let patch = put(Vec3::new(1.6, 0.04, 1.6), patch_place().position, [0.5, 0.38, 0.25]);
    let hub = put(Vec3::new(0.2, 0.9, 0.9), DVec3::new(1.4, 0.9, 0.6), [0.2, 0.2, 0.22]);
    commands.entity(crated).insert(Crate);
    commands.entity(patch).insert(Patch);
    commands.entity(hub).insert(Wheel);
    faults::plant(&mut commands, bench.fault, &mut meshes, &mut materials);
}

/// One beat of the bench.
pub(crate) fn step(mut bench: ResMut<Bench>) {
    bench.frames = bench.frames.wrapping_add(1);
}

/// Puts the crate and the wheel where the bench's beat has them.
pub(crate) fn sync(
    bench: Res<Bench>,
    mut crates: Query<&mut Placed, (With<Crate>, Without<Wheel>)>,
    mut wheels: Query<&mut Placed, (With<Wheel>, Without<Crate>)>,
) {
    let t = f64::from(bench.frames) / 60.0;
    let aside = if bench.fault == Fault::Jump && bench.frames % JUMP == JUMP - 1 { 0.5 } else { 0.0 };
    for mut p in &mut crates {
        p.position.x = 1.5 * (0.8 * t).sin() + aside;
    }
    for mut p in &mut wheels {
        p.rotation = DQuat::from_rotation_x(1.2 * t);
    }
}
