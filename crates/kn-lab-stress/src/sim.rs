//! The lab's scene: picked and scaled by keys, built from its seed, and stepped for one frame's world steps every
//! frame, each frame's time kept for the panel.

use bevy::prelude::*;
use kn_shell::Cast;
use kn_stress::{Kind, Scene, Split, build};

use crate::look::Body;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;
/// The scene's seed.
const SEED: u64 = 1;

/// A frame's times: its total, and its slowest step's network and world times, ms; whether it changed a topology.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Frame {
    pub(crate) total: f64,
    pub(crate) split: [f64; 4],
    pub(crate) network_step: f64,
    pub(crate) world_step: f64,
    pub(crate) event: bool,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) scene: Box<dyn Scene>,
    pub(crate) kind: Kind,
    pub(crate) scale: u32,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<Frame>,
    /// Asked to build the scene again.
    rebuild: bool,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
}

impl Lab {
    /// The lab on scene H, the pile, at scale 1: light enough to open on.
    pub(crate) fn new() -> Self {
        Self {
            scene: build(Kind::Pile, 1, SEED),
            kind: Kind::Pile,
            scale: 1,
            frames: Vec::new(),
            rebuild: false,
            drawn: false,
        }
    }
}

/// The sun, and a sky.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.spawn((
        DirectionalLight { illuminance: 18_000.0, shadow_maps_enabled: false, ..default() },
        Transform::from_xyz(8.0, 14.0, 5.0).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// The largest scale a scene is built at here. Scene I, the 100,000-part train, steps a frame in about 0.4 s at ×2
/// and 1.7 s at ×8 (decisions §18) and peaks at 236 MB at ×1 and 301 MB at ×2 headless: ×2 keeps it watchable and
/// its memory small.
fn largest(kind: Kind) -> u32 {
    if matches!(kind, Kind::Vehicle) { 2 } else { 8 }
}

/// The scenes' keys, in [`Kind::ALL`]'s order: the top row from `1` to `-`.
pub(crate) const KEYS: [KeyCode; Kind::ALL.len()] = [
    KeyCode::Digit1,
    KeyCode::Digit2,
    KeyCode::Digit3,
    KeyCode::Digit4,
    KeyCode::Digit5,
    KeyCode::Digit6,
    KeyCode::Digit7,
    KeyCode::Digit8,
    KeyCode::Digit9,
    KeyCode::Digit0,
    KeyCode::Minus,
];

/// The keys: a scene by its number (`0` the tenth, the pile; `-` the last, scene I), the scale halved or doubled, the scene built again.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    for (key, kind) in KEYS.iter().zip(Kind::ALL) {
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
}

/// Builds the scene again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut lab: ResMut<Lab>, mut cast: Cast<Body>) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    let (kind, scale) = (lab.kind, lab.scale);
    lab.scene = build(kind, scale, SEED);
    lab.frames.clear();
    lab.rebuild = false;
    lab.drawn = false;
}

/// Whether a scene was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat's world steps, in full, and their times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let per = lab.scene.info().steps_per_frame.max(1);
    let mut frame = Frame::default();
    if lab.scene.is_parallel_frame() {
        let (total, s) = lab.scene.step_frame();
        let inv = 1.0 / f64::from(per);
        frame.total = total;
        frame.split = [s.physics, s.networks, s.coupling, s.control];
        frame.network_step = (s.networks + s.coupling) * inv;
        frame.world_step = s.physics * inv;
        frame.event = s.event;
    } else {
        for _ in 0..per {
            let s: Split = lab.scene.step();
            frame.total += s.total();
            frame.split[0] += s.physics;
            frame.split[1] += s.networks;
            frame.split[2] += s.coupling;
            frame.split[3] += s.control;
            frame.network_step = kn_math::det::max(frame.network_step, s.networks + s.coupling);
            frame.world_step = kn_math::det::max(frame.world_step, s.physics);
            frame.event |= s.event;
        }
    }
    lab.frames.push(frame);
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}
