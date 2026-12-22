//! The day every lab is seen in: a sun, the sky's own light from all round it, and a camera exposed for the two, so that a
//! thing in full sun shows the colour it was given and its shaded side a fifth of it (`docs/decisions.md` §267, the terrain
//! lab's cure, given to all).

use bevy::camera::Exposure;
use bevy::light::NotShadowCaster;
use bevy::prelude::*;

use crate::Placed;

/// The sun's illuminance, lux, and where it shines from.
pub const SUN: f32 = 18_000.0;
/// Where it shines from, towards the origin.
pub const FROM: Vec3 = Vec3::new(8.0, 14.0, 5.0);
/// Of a white surface's brightness on flat ground in full sun, the sun's share and the sky's: together 1.
const KEY: f32 = 0.8;
const FILL: f32 = 0.2;
/// The most things drawn that still cast shadows: each is drawn again for every ring of the sun's shadow map.
const MOST: usize = 4_000;

/// The camera's exposure, EV100, at which a white surface on flat ground lit by the sun alone reads [`KEY`]: Bevy's diffuse is
/// `albedo / π · E · cos θ`, scaled by the exposure `2^-EV100 / 1.2`.
#[must_use]
pub fn exposure() -> f32 {
    libm::log2f(SUN * FROM.normalize_or_zero().y / (core::f32::consts::PI * 1.2 * KEY))
}

/// The sky's light at that exposure for a white surface to read [`FILL`] from it alone, cd/m².
#[must_use]
pub fn ambient() -> f32 {
    FILL * 1.2 * libm::exp2f(exposure())
}

/// What a lab's camera is exposed at.
#[must_use]
pub fn lens() -> Exposure {
    Exposure { ev100: exposure() }
}

/// The lab's sun.
#[derive(Component)]
pub struct Sun;

/// A clear day, for a lab's `Startup`.
pub fn day(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.insert_resource(GlobalAmbientLight { brightness: ambient(), ..default() });
    commands.spawn((
        Sun,
        DirectionalLight { illuminance: SUN, shadow_maps_enabled: true, ..default() },
        Transform::from_translation(FROM).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// The sun's shadows go while a scene has more in it than they can be drawn for.
pub(crate) fn shade(placed: Query<(), With<Placed>>, mut sun: Query<&mut DirectionalLight, With<Sun>>) {
    let few = placed.iter().len() <= MOST;
    for mut light in &mut sun {
        if light.shadow_maps_enabled != few {
            light.shadow_maps_enabled = few;
        }
    }
}

/// What is newly drawn see-through, a rotor's disc or water, casts no shadow: the shadow map knows no half shade.
pub(crate) fn clear(
    mut commands: Commands,
    drawn: Query<(Entity, &MeshMaterial3d<StandardMaterial>), Changed<MeshMaterial3d<StandardMaterial>>>,
    materials: Option<Res<Assets<StandardMaterial>>>,
) {
    // An app that draws nothing has none.
    let Some(materials) = materials else { return };
    for (entity, paint) in &drawn {
        if materials.get(&paint.0).is_some_and(|m| matches!(m.alpha_mode, AlphaMode::Blend)) {
            commands.entity(entity).insert(NotShadowCaster);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{FROM, SUN, ambient, exposure};

    /// White ground in full sun reads 1 before the tonemapper, 0.8 of it the sun's.
    #[test]
    fn flat_ground_in_sun_shows_its_own_colour() {
        let scale = libm::exp2f(-exposure()) / 1.2;
        let sun = SUN * FROM.normalize().y / core::f32::consts::PI * scale;
        assert!((sun - 0.8).abs() < 1e-5 && (sun + ambient() * scale - 1.0).abs() < 1e-5, "{sun}");
        assert!(
            (exposure() - 12.27).abs() < 0.01 && (ambient() - 1_190.0).abs() < 10.0,
            "{} {}",
            exposure(),
            ambient()
        );
    }
}
