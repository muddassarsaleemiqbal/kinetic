//! The sky: the backdrop's colour follows the sun's height and the cloud over the map's centre, night through dusk to
//! day, and on bench 2 a sun stands over the map where the sun is and the map darkens with the light reaching it.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Placed;
use kn_shell::draw::f32_of;
use kn_stress::weather::WeatherBench;
use kn_units::Meters;

use crate::sim::Lab;

/// The backdrop at night, at sunrise and sunset, and under a clear noon sky, sRGB.
const NIGHT: [f32; 3] = [0.02, 0.03, 0.07];
const DUSK: [f32; 3] = [0.62, 0.38, 0.3];
const DAY: [f32; 3] = [0.38, 0.6, 0.9];
/// A sky under full cloud, by day.
const OVERCAST: [f32; 3] = [0.55, 0.57, 0.6];

/// How far from the map's middle the sun is drawn, lab units, and its size.
const SUN_DISTANCE: f64 = 110.0;
const SUN_SIZE: f32 = 3.0;

/// Sunlight at which the map is drawn at its full colours, W/m², and its darkest share at night.
const FULL_LIGHT: f64 = 800.0;
const NIGHT_SHARE: f64 = 0.15;

/// The sun's mark.
#[derive(Component)]
pub(crate) struct SunMark;

/// The sun over the map's centre now: its height above the horizon in degrees, its azimuth from north in radians,
/// the sunlight on the ground there, W/m², and the cloud's largest cover.
pub(crate) fn sun(lab: &Lab) -> Option<(f64, f64, f64, f64)> {
    let grid = lab.storm.weather().grid();
    let half = Meters::new(0.5 * crate::map::real(grid.size()) * grid.spacing().value());
    let light = lab.storm.weather().light(lab.storm.now(), half, half, Meters::new(0.0))?;
    let cloud = lab.storm.weather().weather(half, half).map_or(0.0, |w| w.cloud.iter().copied().fold(0.0, f64::max));
    let height = 90.0 - light.sun.zenith.value().to_degrees();
    Some((height, light.sun.azimuth.value(), light.sunlight.global.value(), cloud))
}

/// The share of its full colours the map is drawn at: 1 except on bench 2, where it follows the sunlight.
pub(crate) fn daylight(lab: &Lab) -> f32 {
    if lab.bench != WeatherBench::Sky {
        return 1.0;
    }
    let light = sun(lab).map_or(FULL_LIGHT, |(_, _, global, _)| global);
    f32_of(NIGHT_SHARE + (1.0 - NIGHT_SHARE) * (light / FULL_LIGHT).clamp(0.0, 1.0))
}

/// The backdrop's colour for the sun `height` degrees up under `cloud`.
fn backdrop(height: f64, cloud: f64) -> [f32; 3] {
    let day = mix(DAY, OVERCAST, f32_of(cloud.clamp(0.0, 1.0)));
    if height < -6.0 {
        NIGHT
    } else if height < 0.0 {
        mix(NIGHT, DUSK, f32_of((height + 6.0) / 6.0))
    } else if height < 8.0 {
        mix(DUSK, day, f32_of(height / 8.0))
    } else {
        day
    }
}

/// `a` to `b` by `t`.
fn mix(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    let t = t.clamp(0.0, 1.0);
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    [a0 + (b0 - a0) * t, a1 + (b1 - a1) * t, a2 + (b2 - a2) * t]
}

/// The sun's mark, hidden until bench 2 shows it.
pub(crate) fn spawn(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
) {
    let material = StandardMaterial { base_color: Color::srgb(1.0, 0.93, 0.55), unlit: true, ..default() };
    commands.spawn((
        SunMark,
        Mesh3d(meshes.add(Sphere::new(SUN_SIZE))),
        MeshMaterial3d(materials.add(material)),
        Placed::at(DVec3::ZERO),
        Visibility::Hidden,
    ));
}

/// Colours the backdrop by the sun and the cloud, and on bench 2 puts the sun where it stands.
pub(crate) fn follow(
    lab: Res<Lab>,
    mut clear: ResMut<ClearColor>,
    mut marks: Query<(&mut Placed, &mut Visibility), With<SunMark>>,
) {
    let Some((height, azimuth, _, cloud)) = sun(&lab) else { return };
    let [r, g, b] = backdrop(height, cloud);
    clear.0 = Color::srgb(r, g, b);
    let up = height.to_radians();
    let (east, north, rise) = (azimuth.sin() * up.cos(), azimuth.cos() * up.cos(), up.sin());
    let shown = lab.bench == WeatherBench::Sky && height > -2.0;
    for (mut t, mut v) in &mut marks {
        t.position = DVec3::new(east, rise, -north) * SUN_DISTANCE;
        *v = if shown { Visibility::Inherited } else { Visibility::Hidden };
    }
}
