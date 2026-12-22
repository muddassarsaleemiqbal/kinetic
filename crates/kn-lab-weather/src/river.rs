//! The map bench's river: its water as wide over the map as it lies, a bar between each two stations, wider each second as
//! it floods, and its reading.

use bevy::prelude::*;
use kn_couple_weather::River;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_shell::draw::f32_of;

use crate::map::{ground, place};
use crate::sim::Lab;

/// The narrowest it is drawn, lab units (kilometres), and its thickness.
const LEAST: f32 = 0.12;
const THICK: f32 = 0.04;
/// Over its ground, lab units.
const OVER: f64 = 0.06;

/// The water below a station.
#[derive(Component)]
pub(crate) struct Water(usize);

/// The river's bars, made again when the bench is built.
pub(crate) fn build(
    mut commands: Commands,
    lab: Res<Lab>,
    mut built: Local<Option<u32>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    drawn: Query<Entity, With<Water>>,
) {
    if *built == Some(lab.build) {
        return;
    }
    *built = Some(lab.build);
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    let Some(river) = lab.storm.river() else { return };
    let material =
        materials.add(StandardMaterial { base_color: Color::srgb(0.1, 0.45, 0.95), unlit: true, ..default() });
    for (n, pair) in river.reach().stations.windows(2).enumerate() {
        let [a, b] = pair else { continue };
        let ([ax, az], [bx, bz]) = (a.at, b.at);
        let (east, north) = (0.5 * (ax + bx), -0.5 * (az + bz));
        let from = place(&lab, ax, -az, 0.0);
        let long = f32_of((place(&lab, bx, -bz, 0.0) - from).length());
        let at = place(&lab, east, north, ground(&lab, east, north)) + DVec3::Y * OVER;
        let bar = meshes.add(Cuboid::new(long, THICK, 1.0));
        commands.spawn((Water(n), Mesh3d(bar), MeshMaterial3d(material.clone()), Placed::at(at)));
    }
}

/// Each bar as wide as the water lies below its station.
pub(crate) fn rise(lab: Res<Lab>, mut drawn: Query<(&Water, &mut Placed)>) {
    let Some(river) = lab.storm.river() else { return };
    for (water, mut at) in &mut drawn {
        let wide = river.reach().wide(water.0 + 1).map_or(0.0, |w| w.value() * 1.0e-3);
        at.scale.z = f32_of(wide).max(LEAST);
    }
}

/// What the river does, in words: its flow in, and how deep, wide and fast it runs halfway to the sea.
pub(crate) fn words(river: &River) -> String {
    let reach = river.reach();
    let half = reach.stations.len() / 2;
    let Some(ford) = reach.stations.get(half) else { return "no river".to_owned() };
    let depth = (ford.surface - ford.bed).value();
    let [x, z] = ford.at;
    let speed = reach.at(x, z).map_or(0.0, |(_, v)| v.length());
    let banks = reach.plain.map_or(0.0, |p| p.banks.value());
    let stands = if depth > banks { "over its banks" } else { "inside its banks" };
    format!(
        "river on the west plain: {:.0} m³/s off its land; its ford {depth:.1} m deep, {speed:.1} m/s, {:.0} m wide, {stands} \
         ({banks:.1} m)",
        river.enters().value(),
        reach.wide(half).map_or(0.0, kn_units::Meters::value),
    )
}
