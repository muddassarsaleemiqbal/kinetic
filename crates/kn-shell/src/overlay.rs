//! The performance overlay (plan, R9): frame rate, frame time, entities and memory, live. F3 shows and hides it, and
//! F4 clears the picture of it and every other panel ([`crate::hide`]).

use bevy::diagnostic::{DiagnosticsStore, EntityCountDiagnosticsPlugin, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use bevy::text::FontSize;
use bevy::ui::UiSystems;

/// Measures the frame and draws the overlay.
pub struct OverlayPlugin;

impl Plugin for OverlayPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins((FrameTimeDiagnosticsPlugin::default(), EntityCountDiagnosticsPlugin::default()))
            .init_resource::<OverlayLines>()
            .add_systems(Startup, spawn)
            .add_systems(Update, (toggle, refresh))
            .add_systems(PostUpdate, crate::hide::hide.before(UiSystems::Prepare));
    }
}

#[derive(Component)]
struct Overlay;

/// Lines other systems add to the overlay, by name, in name order: the physics lab's step time.
#[derive(Resource, Default)]
pub struct OverlayLines(pub std::collections::BTreeMap<&'static str, String>);

fn spawn(mut commands: Commands) {
    commands.spawn((
        Overlay,
        Text::new(""),
        TextFont { font_size: FontSize::Px(14.0), ..default() },
        TextColor(Color::srgb(0.95, 0.95, 0.9)),
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.55)),
        Node {
            position_type: PositionType::Absolute,
            top: px(8.0),
            left: px(8.0),
            padding: UiRect::all(px(6.0)),
            ..default()
        },
    ));
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, mut overlay: Query<&mut Visibility, With<Overlay>>) {
    if keys.just_pressed(KeyCode::F3) {
        for mut v in &mut overlay {
            *v = if *v == Visibility::Hidden { Visibility::Inherited } else { Visibility::Hidden };
        }
    }
}

fn value(store: &DiagnosticsStore, path: &bevy::diagnostic::DiagnosticPath) -> Option<f64> {
    store.get(path).and_then(bevy::diagnostic::Diagnostic::smoothed)
}

fn refresh(store: Res<DiagnosticsStore>, lines: Res<OverlayLines>, mut overlay: Query<&mut Text, With<Overlay>>) {
    let fps = value(&store, &FrameTimeDiagnosticsPlugin::FPS).unwrap_or(0.0);
    let ms = value(&store, &FrameTimeDiagnosticsPlugin::FRAME_TIME).unwrap_or(0.0);
    let entities = value(&store, &EntityCountDiagnosticsPlugin::ENTITY_COUNT).unwrap_or(0.0);
    // The process's resident memory, read from the operating system each frame (Bevy's system-information
    // diagnostic did not refresh the process's own entry on macOS: the agent player's first bug).
    let memory = memory_stats::memory_stats().map_or(0.0, |m| gib(m.physical_mem));
    for mut text in &mut overlay {
        text.0 = format!("{fps:5.1} fps  {ms:5.2} ms\n{entities:.0} entities\n{memory:.2} GiB");
        for line in lines.0.values() {
            text.0.push('\n');
            text.0.push_str(&crate::text::ascii(line));
        }
    }
}

/// Bytes as gibibytes, for the overlay's text only.
fn gib(bytes: usize) -> f64 {
    let mib = u32::try_from(bytes / (1024 * 1024)).unwrap_or(u32::MAX);
    f64::from(mib) / 1024.0
}
