//! The lab's scene: picked and scaled by keys, built again when asked, and stepped one 60 fps frame every frame,
//! each frame's times kept for the panel.

use bevy::prelude::*;
use kn_stress::air_water::{AirWaterKind, AirWaterScene, FleetSplit, Scene};

use crate::look::Drawn;
use crate::scenery::Scenery;

/// Frames the panel's averages and worsts run over.
pub(crate) const WINDOW: usize = 120;

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) scene: Scene,
    pub(crate) kind: AirWaterKind,
    pub(crate) scale: u32,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<FleetSplit>,
    /// Asked to build the scene again.
    rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
    /// Its scenery is laid.
    pub(crate) laid: bool,
    /// Stepping is paused.
    pub(crate) paused: bool,
    /// The box its bodies spanned when built (the ground and anything over 100 m left out), lowest and highest.
    pub(crate) span: (Vec3, Vec3),
}

impl Lab {
    /// The lab on AW5, the aircraft, at scale 1: light enough to open on.
    pub(crate) fn new() -> Self {
        let kind = AirWaterKind::Aircraft;
        Self {
            scene: kind.scene(1),
            kind,
            scale: 1,
            frames: Vec::new(),
            rebuild: false,
            drawn: false,
            laid: false,
            paused: false,
            span: (Vec3::ZERO, Vec3::ZERO),
        }
    }
}

/// The sun, and a stormy sky.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.5, 0.58, 0.66)));
    commands.spawn((
        DirectionalLight { illuminance: 15_000.0, shadow_maps_enabled: false, ..default() },
        Transform::from_xyz(8.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// The largest scale a scene is built at here: the 100,000-part ship, the trucks (about 0.4 s a frame at ×2 on the
/// test machine) and the coast, which holds the ship, stop at ×2 to stay watchable.
const fn largest(kind: AirWaterKind) -> u32 {
    match kind {
        AirWaterKind::Ship | AirWaterKind::Vehicles | AirWaterKind::Coast => 2,
        _ => 8,
    }
}

/// The keys: a scene by its number, the scale halved or doubled, the scene built again, a pause.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4, KeyCode::Digit5, KeyCode::Digit6];
    for (key, kind) in digits.iter().zip(AirWaterKind::ALL) {
        if keys.just_pressed(*key) {
            lab.kind = kind;
            lab.scale = lab.scale.min(largest(kind));
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::BracketLeft) && lab.scale > 1 {
        lab.scale /= 2;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::BracketRight) && lab.scale < largest(lab.kind) {
        lab.scale *= 2;
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::Space) {
        lab.paused = !lab.paused;
    }
}

/// What a rebuild clears: the drawn bodies and the scenery.
type Cleared<'w, 's> = Query<'w, 's, Entity, Or<(With<Drawn>, With<Scenery>)>>;

/// Builds the scene again when asked, clearing what was drawn and laid.
pub(crate) fn rebuild(mut commands: Commands, mut lab: ResMut<Lab>, drawn: Cleared) {
    if !lab.rebuild {
        return;
    }
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    let (kind, scale) = (lab.kind, lab.scale);
    lab.scene = kind.scene(scale);
    lab.frames.clear();
    lab.rebuild = false;
    lab.drawn = false;
    lab.laid = false;
}

/// One 60 fps frame of the scene, in full, and its times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn || lab.paused {
        return;
    }
    let split = lab.scene.frame();
    lab.frames.push(split);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}
