//! The planted faults, each made the way it comes about by accident.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::draw::f32_of;
use kn_shell::{Leap, Placed, Stage};

use crate::benches::Fault;
use crate::scene::{Bench, Drawn, EVERY, Patch, patch_place};

use kn_shell::camera::Flyer;

/// The block placed in single precision, and where it should be.
#[derive(Component)]
pub(crate) struct Shaken(DVec3);

/// Adds to the bench what its fault needs beside it.
pub(crate) fn plant(
    commands: &mut Commands,
    fault: Fault,
    meshes: &mut Assets<Mesh>,
    materials: &mut Assets<StandardMaterial>,
) {
    let mut paint = |base_color: Color, emissive: LinearRgba| {
        MeshMaterial3d(materials.add(StandardMaterial { base_color, emissive, ..default() }))
    };
    let light = paint(Color::srgb(0.9, 0.9, 0.85), LinearRgba::BLACK);
    match fault {
        Fault::Coplanar => {
            let dark = paint(Color::srgb(0.12, 0.12, 0.15), LinearRgba::BLACK);
            let top = DVec3::new(-2.2, 0.55, -0.6);
            let slab = Mesh3d(meshes.add(Cuboid::new(1.6, 0.1, 1.2)));
            commands.spawn((Drawn, slab.clone(), light, Placed::at(top)));
            commands.spawn((Drawn, slab, dark, Placed::at(top).turned(kn_math::DQuat::from_rotation_y(0.5))));
        }
        Fault::NotANumber => {
            let lamp = paint(Color::srgb(0.9, 0.9, 0.85), LinearRgba::rgb(f32::NAN, f32::NAN, f32::NAN));
            let bulb = Mesh3d(meshes.add(Cuboid::from_length(0.02)));
            commands.spawn((Drawn, bulb, lamp, Placed::at(DVec3::new(2.4, 0.9, -1.78))));
        }
        Fault::Shake => {
            let at = DVec3::new(-0.6, 1.4, 3.0);
            let block = Mesh3d(meshes.add(Cuboid::new(0.8, 0.5, 0.4)));
            // Drawn where it is put, whatever the moment.
            commands.spawn((Drawn, Shaken(at), block, light, Leap(0.0), Placed::at(at)));
        }
        Fault::None | Fault::Gap | Fault::Jump => {}
    }
}

/// Makes the ground patch again every half second: swapped in place, or, where the gap is planted, taken away in one
/// frame and put back in the next.
pub(crate) fn gap(
    mut commands: Commands,
    bench: Res<Bench>,
    patches: Query<(Entity, &Mesh3d, &MeshMaterial3d<StandardMaterial>), With<Patch>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut taken: Local<Option<MeshMaterial3d<StandardMaterial>>>,
) {
    let made = Mesh::from(Cuboid::new(1.6, 0.04, 1.6));
    if let Some(material) = taken.take() {
        commands.spawn((Drawn, Patch, Mesh3d(meshes.add(made)), material, patch_place()));
        return;
    }
    if !bench.frames.is_multiple_of(EVERY) {
        return;
    }
    for (entity, mesh, material) in &patches {
        if bench.fault == Fault::Gap {
            *taken = Some(material.clone());
            commands.entity(entity).despawn();
        } else if let Some(mut old) = meshes.get_mut(&mesh.0) {
            *old = made.clone();
        }
    }
}

/// Places the shaken block as code that forgets the stage would: its place and the camera's each narrowed to single
/// precision in the world, and only then taken from one another.
pub(crate) fn shake(stage: Res<Stage>, camera: Query<&Flyer>, mut blocks: Query<(&Shaken, &mut Placed)>) {
    let Ok(flyer) = camera.single() else { return };
    let coarse = |p: DVec3| {
        let w = p + stage.aside();
        DVec3::new(f64::from(f32_of(w.x)), f64::from(f32_of(w.y)), f64::from(f32_of(w.z)))
    };
    for (block, mut place) in &mut blocks {
        place.position = flyer.eye + (coarse(block.0) - coarse(flyer.eye));
    }
}
