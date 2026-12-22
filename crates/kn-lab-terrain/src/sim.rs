//! The lab's bench: picked, scaled and wetted by keys, built, and stepped for one frame's four steps every frame,
//! each frame's time kept for the panel.

use std::time::Instant;

use bevy::camera::Exposure;
use bevy::prelude::*;
use kn_shell::Cast;
use kn_shell::camera::Flyer;
use kn_stress::machines::digger::Cabs;
use kn_stress::terrain::benches::{Bench, Wetness};
use kn_stress::terrain::{Site, TerrainKind};
use kn_terrain_world::CellPos;

use crate::look::Thing;
use crate::palette;

/// Frames the panel's averages and worsts run over.
const WINDOW: usize = 120;

/// A frame's times, ms: its whole, and by side.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Frame {
    pub(crate) total: f64,
    pub(crate) physics: f64,
    pub(crate) terrain: f64,
    pub(crate) ground: f64,
}

/// What a person does with the spade.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Spade {
    Dig,
    Lay,
}

/// The lab's state.
#[derive(Resource)]
pub(crate) struct Lab {
    pub(crate) site: Site,
    /// The cabs of the diggers on it, whose levers the keys take (`levers`).
    pub(crate) cabs: Option<Cabs>,
    pub(crate) bench: Bench,
    pub(crate) wet: Wetness,
    /// The last frames' times, oldest first.
    pub(crate) frames: Vec<Frame>,
    /// Asked to build the bench again.
    rebuild: bool,
    /// The cell under the pointer (`hover`), and what the spade does there.
    pub(crate) at: Option<CellPos>,
    spade: Option<Spade>,
    /// Its bodies are drawn.
    pub(crate) drawn: bool,
}

impl Lab {
    /// The lab on bench 1, the plates, moist: light enough to open on.
    pub(crate) fn new() -> Self {
        let (bench, wet) = (Bench::Plates, Wetness::Moist);
        let (site, cabs) = bench.open(wet);
        Self { site, cabs, bench, wet, frames: Vec::new(), rebuild: false, at: None, spade: None, drawn: false }
    }

    /// The monster scene and scale bench 6 is on, if it is on it.
    const fn monster(&self) -> Option<(TerrainKind, u32)> {
        match self.bench {
            Bench::Monster(kind, k) => Some((kind, k)),
            _ => None,
        }
    }
}

/// The sun, the sky's fill light and a sky.
pub(crate) fn spawn_light(mut commands: Commands) {
    commands.insert_resource(ClearColor(Color::srgb(0.55, 0.68, 0.82)));
    commands.insert_resource(GlobalAmbientLight { brightness: palette::ambient(), ..default() });
    commands.spawn((
        DirectionalLight { illuminance: palette::SUN, shadow_maps_enabled: false, ..default() },
        Transform::from_translation(palette::SUN_FROM).looking_at(Vec3::ZERO, Vec3::Y),
    ));
}

/// Sets the camera's exposure for the sun (`palette::exposure`), once it is spawned.
pub(crate) fn expose(mut commands: Commands, camera: Query<Entity, With<Flyer>>) {
    for entity in &camera {
        commands.entity(entity).insert(Exposure { ev100: palette::exposure() });
    }
}

/// The largest scale a monster scene is built at here. T5, ten vehicles crossing a 128 km world, keeps the ground
/// near each, and at ×8 eighty of them: ×2 keeps it watchable.
const fn largest(kind: TerrainKind) -> u32 {
    if matches!(kind, TerrainKind::Streaming) { 2 } else { 8 }
}

/// The monster scene after `kind`, round from T6 to T1.
fn after(kind: TerrainKind) -> TerrainKind {
    let all = TerrainKind::ALL;
    let at = all.iter().position(|k| *k == kind).unwrap_or(0);
    all.get(at + 1).copied().unwrap_or(TerrainKind::Trench)
}

/// The keys: a bench by its number, the monster scene and its scale, the ground's wetness, the bench built again.
pub(crate) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>) {
    let digits = [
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
    ];
    for (n, key) in (1..).zip(digits) {
        if keys.just_pressed(key)
            && let Some(bench) = Bench::numbered(n)
        {
            lab.bench = bench;
            lab.rebuild = true;
        }
    }
    if let Some((kind, k)) = lab.monster() {
        let mut next = (kind, k);
        if keys.just_pressed(KeyCode::Tab) {
            let kind = after(kind);
            next = (kind, k.min(largest(kind)));
        }
        if keys.just_pressed(KeyCode::BracketLeft) && k > 1 {
            next.1 = k / 2;
        }
        if keys.just_pressed(KeyCode::BracketRight) && k < largest(kind) {
            next.1 = k * 2;
        }
        if next != (kind, k) {
            lab.bench = Bench::Monster(next.0, next.1);
            lab.rebuild = true;
        }
    }
    if keys.just_pressed(KeyCode::KeyM) && lab.bench.wets() {
        lab.wet = lab.wet.next();
        lab.rebuild = true;
    }
    if keys.just_pressed(KeyCode::KeyP) {
        lab.site.pump();
    }
    lab.spade = match (keys.pressed(KeyCode::KeyX), keys.pressed(KeyCode::KeyC)) {
        (true, false) => Some(Spade::Dig),
        (false, true) => Some(Spade::Lay),
        _ => None,
    };
    if keys.just_pressed(KeyCode::KeyR) {
        lab.rebuild = true;
    }
}

/// Builds the bench again when asked, clearing what was drawn.
pub(crate) fn rebuild(mut lab: ResMut<Lab>, mut cast: Cast<Thing>) {
    if !lab.rebuild {
        return;
    }
    cast.clear();
    let (bench, wet) = (lab.bench, lab.wet);
    (lab.site, lab.cabs) = bench.open(wet);
    lab.frames.clear();
    lab.rebuild = false;
    lab.drawn = false;
}

/// Whether a bench was just built and is not drawn yet.
pub(crate) fn fresh(lab: Res<Lab>) -> bool {
    !lab.drawn
}

/// One beat's four steps, in full, and their times.
pub(crate) fn step(mut lab: ResMut<Lab>) {
    if !lab.drawn {
        return;
    }
    let start = Instant::now();
    match lab.at.zip(lab.spade) {
        Some((cell, Spade::Dig)) => lab.site.dig(cell),
        Some((cell, Spade::Lay)) => lab.site.lay(cell),
        None => {}
    }
    let s = lab.site.frame();
    let total = start.elapsed().as_secs_f64() * 1e3;
    lab.frames.push(Frame { total, physics: s.physics, terrain: s.terrain, ground: s.ground });
    if lab.frames.len() > WINDOW {
        lab.frames.remove(0);
    }
}
