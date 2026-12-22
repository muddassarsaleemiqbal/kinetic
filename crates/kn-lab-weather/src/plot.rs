//! Bench 3's mud plot on the map: T2's 200 m site at the map's centre, drawn a kilometre wide so it shows from the
//! camera's height, raised over the relief and coloured each frame by its road film's water, its ice and its snow, as
//! the ground overlay colours them. The site's own ground and its machines are the terrain lab's to draw.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_stress::weather::WeatherBench;
use kn_units::Meters;

use crate::map::{ground, place, real};
use crate::sim::Lab;

/// The plot's drawn width and thickness, lab units, and how far over the relief it stands.
const WIDTH: f32 = 1.0;
const THICK: f32 = 0.05;
const RAISE: f64 = 0.3;

/// Bare mud's colour, sRGB.
const MUD: [f32; 3] = [0.42, 0.3, 0.2];

/// The plot's mark.
#[derive(Component)]
pub(crate) struct Plot;

/// Its colour.
#[derive(Default)]
pub(crate) struct Paint(Option<Handle<StandardMaterial>>);

/// Puts the plot at the map's centre on bench 3 and colours it by its ground; hides it on every other bench.
pub(crate) fn draw(
    mut commands: Commands,
    lab: Res<Lab>,
    mut paint: Local<Paint>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut plots: Query<(&mut Placed, &mut Visibility), With<Plot>>,
) {
    let shown = lab.bench == WeatherBench::Ground;
    let grid = lab.storm.weather().grid();
    let half = 0.5 * real(grid.size()) * grid.spacing().value();
    let material = paint
        .0
        .get_or_insert_with(|| materials.add(StandardMaterial { base_color: Color::WHITE, unlit: true, ..default() }))
        .clone();
    if let Some(cover) = lab.storm.weather().cover(Meters::new(half), Meters::new(half))
        && let Some(mut m) = materials.get_mut(&material)
    {
        let [r, g, b] = crate::overlay::wet(MUD, &cover);
        m.base_color = Color::srgb(r, g, b);
    }
    let at = place(&lab, half, half, ground(&lab, half, half)) + DVec3::Y * RAISE;
    if plots.is_empty() {
        commands.spawn((
            Plot,
            Mesh3d(meshes.add(Cuboid::new(WIDTH, THICK, WIDTH))),
            MeshMaterial3d(material),
            Placed::at(at),
            if shown { Visibility::Inherited } else { Visibility::Hidden },
        ));
        return;
    }
    for (mut t, mut v) in &mut plots {
        t.position = at;
        *v = if shown { Visibility::Inherited } else { Visibility::Hidden };
    }
}
