//! The lab's bench: picked and set by keys, built again when asked, and stepped one 60 fps frame every frame, each
//! frame's times kept for the panel.

use std::time::Instant;

use bevy::prelude::*;
use bevy::render::renderer::{RenderDevice, RenderQueue};
use kn_stress::air_water::{AirWaterKind, AirWaterScene, FleetSplit};

use crate::gpu::{self, Gap};
use crate::look::Drawn;
use crate::rig::{Rig, STATIONS};
use crate::scenery::Scenery;

/// Frames the panel's averages and worsts run over.
pub(crate) const WINDOW: usize = 120;

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    /// The bench's number, 1 to 6, and its station.
    pub(crate) bench: u8,
    pub(crate) station: u8,
    pub(crate) rig: Rig,
    /// Bench 1's wind, m/s.
    pub(crate) wind: f64,
    /// Bench 6's scene and scale.
    pub(crate) kind: AirWaterKind,
    pub(crate) scale: u32,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<FleetSplit>,
    /// The last check of the sea on the graphics card: the time it was made at, s, and what it found.
    pub(crate) parity: Option<(f64, Result<Gap, String>)>,
    /// Asked to build the bench again.
    rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
    /// Its scenery is laid.
    pub(crate) laid: bool,
    /// Stepping is paused.
    pub(crate) paused: bool,
    /// The box its bodies spanned when built (the ground and anything over 100 m left out), lowest and highest.
    pub(crate) span: (Vec3, Vec3),
    /// Where the craft the camera goes along with was at the last frame.
    pub(crate) followed: Option<Vec3>,
}

/// Bench 1's wind to start with, its least and most, and a key's step, m/s.
const WIND: (f64, f64, f64, f64) = (25.0, 5.0, 60.0, 5.0);

impl Lab {
    /// The lab on bench 6 with AW5, the aircraft, at scale 1: light enough to open on.
    pub(crate) fn new() -> Self {
        let kind = AirWaterKind::Aircraft;
        Self {
            bench: 6,
            station: 4,
            rig: Rig::build((6, 4), WIND.0, (kind, 1)),
            wind: WIND.0,
            kind,
            scale: 1,
            frames: Vec::new(),
            parity: None,
            rebuild: false,
            drawn: false,
            laid: false,
            paused: false,
            span: (Vec3::ZERO, Vec3::ZERO),
            followed: None,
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

/// The keys: a bench by its number, its next station, its act, the wind or the scale, the bench built again, a pause.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4, KeyCode::Digit5, KeyCode::Digit6];
    for (key, bench) in digits.iter().zip(1_u8..) {
        if keys.just_pressed(*key) && lab.bench != bench {
            (lab.bench, lab.station) = (bench, 0);
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::Tab) {
        let stations = STATIONS.get(usize::from(lab.bench.saturating_sub(1))).copied().unwrap_or(1);
        lab.station = (lab.station + 1) % stations.max(1);
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::Enter) {
        lab.rig.act();
        lab.drawn &= !lab.rig.restands();
    }
    let steps = [(KeyCode::BracketLeft, false), (KeyCode::BracketRight, true)];
    for (_, up) in steps.into_iter().filter(|(key, _)| keys.just_pressed(*key)) {
        match lab.bench {
            1 => {
                let (_, least, most, step) = WIND;
                lab.wind = (lab.wind + if up { step } else { -step }).clamp(least, most);
                let wind = lab.wind;
                if let Rig::Tunnel(tunnel) = &mut lab.rig {
                    tunnel.wind = wind;
                }
            }
            6 => {
                let scale = if up { lab.scale * 2 } else { lab.scale / 2 };
                if (1..=largest(lab.kind)).contains(&scale) {
                    lab.scale = scale;
                    lab.rebuild = true;
                }
            }
            _ => {}
        }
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

/// Builds the bench again when asked, clearing what was drawn and laid.
pub(crate) fn rebuild(mut commands: Commands, mut lab: ResMut<Lab>, drawn: Cleared) {
    if !lab.rebuild {
        return;
    }
    for entity in &drawn {
        commands.entity(entity).despawn();
    }
    if lab.bench == 6 {
        lab.kind = AirWaterKind::ALL.get(usize::from(lab.station)).copied().unwrap_or(lab.kind);
        lab.scale = lab.scale.min(largest(lab.kind));
    }
    lab.rig = Rig::build((lab.bench, lab.station), lab.wind, (lab.kind, lab.scale));
    lab.frames.clear();
    lab.parity = None;
    lab.rebuild = false;
    lab.drawn = false;
    lab.laid = false;
}

/// One 60 fps frame of the bench, in full, and its times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn || lab.paused {
        return;
    }
    let split = if let Rig::Scene(scene) = &mut lab.rig {
        scene.frame()
    } else {
        let started = Instant::now();
        lab.rig.frame();
        FleetSplit { water: started.elapsed().as_secs_f64() * 1e3, ..FleetSplit::default() }
    };
    lab.frames.push(split);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}

/// `G`: the scene's sea at this moment worked out on the graphics card and set against the simulation's.
pub(crate) fn check_sea(
    keys: Res<ButtonInput<KeyCode>>,
    mut lab: ResMut<Lab>,
    device: Res<RenderDevice>,
    queue: Res<RenderQueue>,
) {
    if !keys.just_pressed(KeyCode::KeyG) {
        return;
    }
    let found = match &lab.rig {
        Rig::Scene(scene) => scene.sea().map(|sea| {
            let now = scene.now();
            (now.value(), gpu::compare((&device, &queue), sea.ocean(), now))
        }),
        _ => None,
    };
    if found.is_some() {
        lab.parity = found;
    }
}
