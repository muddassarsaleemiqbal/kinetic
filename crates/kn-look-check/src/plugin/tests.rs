//! A run with one of each fault, and one with none.

use bevy::input::InputPlugin;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::{LabPlugin, OverlayLines, Placed};

use super::LookCheckPlugin;
use crate::finding::Finding;

/// Runs an app with what `fill` puts in it, four pictures and then two held, and returns the faults found by their
/// checks.
fn found(name: &str, fill: impl Fn(&mut World)) -> Vec<(String, String)> {
    let file = std::env::temp_dir().join(format!("kn-look-check-{name}-{}.jsonl", std::process::id()));
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, AssetPlugin::default(), InputPlugin, TransformPlugin))
        .init_asset::<Mesh>()
        .init_asset::<StandardMaterial>()
        .init_resource::<OverlayLines>()
        .add_plugins((LabPlugin, LookCheckPlugin(file.to_string_lossy().into_owned())));
    fill(app.world_mut());
    for _ in 0..4 {
        app.update();
    }
    app.world_mut().resource_mut::<Time<Virtual>>().pause();
    app.update();
    app.update();
    let text = std::fs::read_to_string(&file).expect("the findings");
    let _ = std::fs::remove_file(&file);
    let lines: Vec<Finding> = text.lines().map(|l| serde_json::from_str(l).expect("a finding")).collect();
    let pictures = lines.iter().filter(|l| matches!(l, Finding::Count { .. })).count();
    assert_eq!(pictures, 6);
    lines
        .into_iter()
        .filter_map(|l| if let Finding::Fault { check, what, .. } = l { Some((check, what)) } else { None })
        .collect()
}

/// A box of `size` with a paint made for it alone, white as every other, shown.
fn slab(world: &mut World, size: Vec3) -> (Mesh3d, MeshMaterial3d<StandardMaterial>, InheritedVisibility) {
    let mesh = world.resource_mut::<Assets<Mesh>>().add(Cuboid::from_size(size));
    let paint = world.resource_mut::<Assets<StandardMaterial>>().add(StandardMaterial::default());
    (Mesh3d(mesh), MeshMaterial3d(paint), InheritedVisibility::VISIBLE)
}

#[test]
fn a_whole_scene_is_clean() {
    let faults = found("clean", |world| {
        for x in [0.0, 1.0, 5.0] {
            let slab = slab(world, Vec3::ONE);
            world.spawn((slab, Placed::at(DVec3::new(x, 0.5 * x, 0.0))));
        }
    });
    assert_eq!(faults, []);
}

#[test]
fn a_piece_with_no_place_and_a_line_with_no_number_are_found() {
    let lost = found("nowhere", |world| {
        let slab = slab(world, Vec3::ONE);
        world.spawn((slab, Placed::at(DVec3::ZERO.with_y(f64::NAN))));
        world.spawn(Text::new(format!("sees {:.0} m, inflated to {:.0} bar", f64::INFINITY, 2.0)));
        world.spawn(Text::new("inflated to 2 bar"));
    });
    let told: Vec<&str> = lost.iter().filter(|(check, _)| check == "CK-12").map(|(_, what)| what.as_str()).collect();
    assert!(told.iter().any(|w| w.contains("stands nowhere")), "{lost:?}");
    assert_eq!(told.iter().filter(|w| w.starts_with("a panel says")).count(), 1, "{lost:?}");
}

#[test]
fn a_mesh_nothing_placed_a_broken_one_and_two_in_one_plane_are_found() {
    let stray = found("stray", |world| {
        let slab = slab(world, Vec3::ONE);
        world.spawn((slab, Transform::from_xyz(3.0, 0.0, 0.0)));
    });
    assert!(stray.iter().all(|(check, _)| check == "CK-4") && !stray.is_empty(), "{stray:?}");
    let broken = found("broken", |world| {
        let slab = slab(world, Vec3::new(1.0, 0.0, 1.0));
        world.spawn((slab, Placed::at(DVec3::ZERO)));
    });
    assert!(broken.iter().any(|(check, what)| check == "CK-3" && what.contains("without area")), "{broken:?}");
    let two = |name: &str, colours: [Color; 2]| {
        found(name, |world| {
            for (x, base_color) in [0.0, 0.4].into_iter().zip(colours) {
                let (mesh, _, shown) = slab(world, Vec3::ONE);
                let mut paints = world.resource_mut::<Assets<StandardMaterial>>();
                let paint = MeshMaterial3d(paints.add(StandardMaterial { base_color, ..default() }));
                world.spawn((mesh, paint, shown, Placed::at(DVec3::X * x)));
            }
        })
    };
    // Two paints made apart that look the same show no difference, whichever is on top.
    assert_eq!(two("alike", [Color::WHITE; 2]), []);
    let fighting = two("fighting", [Color::WHITE, Color::BLACK]);
    // Their tops, bottoms, fronts and backs.
    assert!(
        matches!(fighting.as_slice(), [(check, what)] if check == "CK-5" && what.contains("2.4000")),
        "{fighting:?}"
    );
}

/// A broken mesh that is made with the lab and worn by something pictures later is found when it is.
#[test]
fn a_broken_mesh_kept_for_later_is_found_when_it_is_drawn() {
    /// What something will wear, and the pictures until it does.
    #[derive(Resource)]
    struct Kept(Option<(Mesh3d, MeshMaterial3d<StandardMaterial>, InheritedVisibility)>, u32);
    let wears = |mut commands: Commands, mut kept: ResMut<Kept>| {
        kept.1 = kept.1.saturating_sub(1);
        if kept.1 == 0
            && let Some(slab) = kept.0.take()
        {
            commands.spawn((slab, Placed::at(DVec3::ZERO)));
        }
    };
    let broken = found("kept", |world| {
        let slab = slab(world, Vec3::new(1.0, 0.0, 1.0));
        world.insert_resource(Kept(Some(slab), 3));
        world.resource_mut::<Schedules>().add_systems(Update, wears);
    });
    assert_eq!(broken.iter().filter(|(check, _)| check == "CK-3").count(), 1, "{broken:?}");
}
