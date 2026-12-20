//! The lab's scene: picked and scaled by keys, built, and stepped for one frame's four steps every frame, each frame's
//! time kept for the panel.

use bevy::prelude::*;
use kn_stress::damage::{DamageKind, DamageSplit, Scene, YEAR, bench};
use kn_units::Seconds;

use crate::look::Drawn;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;
/// The largest scale a scene is built at.
const LARGEST: u32 = 8;
/// Frames the determinism check runs: two seconds.
const CHECKED: u32 = 120;

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) scene: Scene,
    pub(crate) kind: DamageKind,
    pub(crate) scale: u32,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<DamageSplit>,
    /// The last calendar skip's time, ms, and how long it skipped, days.
    pub(crate) skipped: Option<(f64, f64)>,
    /// The last determinism check: its scene and scale, and its hashes on one thread and ten.
    pub(crate) checked: Option<(DamageKind, u32, [Option<u64>; 2])>,
    /// Asked to build the scene again.
    rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
}

impl Lab {
    /// The lab on DW5, the fires, at ×1: the lightest scene to open on.
    pub(crate) fn new() -> Self {
        Self {
            scene: build(DamageKind::Fire, 1),
            kind: DamageKind::Fire,
            scale: 1,
            frames: Vec::new(),
            skipped: None,
            checked: None,
            rebuild: false,
            drawn: false,
        }
    }
}

/// `kind` at `scale`; an empty scene for one not built.
fn build(kind: DamageKind, scale: u32) -> Scene {
    kind.scene(scale).unwrap_or_default()
}

/// The sun, and a sky.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.spawn((
        DirectionalLight { illuminance: 18_000.0, shadow_maps_enabled: false, ..default() },
        Transform::from_xyz(8.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// The scene after `kind` in the design's order, back to the first after the last.
fn next(kind: DamageKind) -> DamageKind {
    let all = DamageKind::ALL;
    let at = all.iter().position(|&k| k == kind).map_or(0, |i| i + 1);
    all.get(at).or_else(|| all.first()).copied().unwrap_or(kind)
}

/// The keys: the next scene, the scale halved or doubled, the scene built again, a calendar skip, the check.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    if keys.just_pressed(KeyCode::Tab) {
        lab.kind = next(lab.kind);
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::BracketLeft) && lab.scale > 1 {
        lab.scale /= 2;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::BracketRight) && lab.scale < LARGEST {
        lab.scale *= 2;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
    for (key, span) in [(KeyCode::KeyT, YEAR * 30.0 / 365.0), (KeyCode::KeyY, YEAR)] {
        if keys.just_pressed(key) {
            let took = lab.scene.skip(Seconds::new(span));
            lab.skipped = Some((took, span / 86_400.0));
        }
    }
    if keys.just_pressed(KeyCode::KeyH) {
        let (kind, scale) = (lab.kind, lab.scale);
        lab.checked = Some((kind, scale, bench::determinism(kind, scale, CHECKED)));
    }
}

/// Builds the scene again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut commands: Commands, mut lab: ResMut<Lab>, drawn: Query<Entity, With<Drawn>>) {
    if !lab.rebuild {
        return;
    }
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    let (kind, scale) = (lab.kind, lab.scale);
    lab.scene = build(kind, scale);
    lab.frames.clear();
    lab.skipped = None;
    lab.rebuild = false;
    lab.drawn = false;
}

/// One frame's four steps, in full, and their times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let frame = lab.scene.frame();
    lab.frames.push(frame);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}
