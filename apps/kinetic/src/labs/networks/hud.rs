//! The panel and the keys: the nearest bench's readouts and keys, the lab's own keys, and the flow view's legend.

use bevy::prelude::*;
use bevy::text::FontSize;
use kn_math::DVec3;

use super::bench::Lab;
use crate::labs::camera::Flyer;

/// The readout panel.
#[derive(Component)]
pub(super) struct Panel;

/// The key list.
#[derive(Component)]
pub(super) struct Help;

/// The lab's own keys.
const LAB_KEYS: &str = "1-4 go to a bench   V flow view   R reset\nWASD fly  Q/E down/up  Shift fast\nright mouse look   F3 overlay   hover to read";
/// The flow view's legend.
const LEGEND: &str = "FLOW VIEW\ncables: pulses move 0.1 m/s per ampere (to 4 m/s)\n  the way the current flows; brighter = higher voltage\n  12-48 V DC amber, 480 V DC violet; AC L1 brown, L2 white,\n  L3 grey-blue, N blue; glowing orange = over its rating\nhoses: particles move at the liquid's own speed (Q/A)\n  oil gold, diesel red, coolant green; brighter = higher pressure\ntint: conductor and body temperature (blue 20 °C to red 100 °C)";

pub(super) fn spawn(mut commands: Commands) {
    let font = TextFont { font_size: FontSize::Px(13.0), ..default() };
    commands.spawn((
        Panel,
        Text::new(""),
        font.clone(),
        TextColor(Color::srgb(0.95, 0.95, 0.9)),
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.55)),
        Node {
            position_type: PositionType::Absolute,
            top: px(8.0),
            right: px(8.0),
            max_width: px(400.0),
            padding: UiRect::all(px(6.0)),
            ..default()
        },
    ));
    commands.spawn((
        Help,
        Text::new(""),
        font,
        TextColor(Color::srgba(1.0, 1.0, 1.0, 0.85)),
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.45)),
        Node {
            position_type: PositionType::Absolute,
            bottom: px(28.0),
            left: px(8.0),
            padding: UiRect::all(px(6.0)),
            ..default()
        },
    ));
}

/// The lab's keys, and each bench's.
pub(super) fn keys(
    keys: Res<ButtonInput<KeyCode>>,
    mut lab: ResMut<Lab>,
    mut camera: Query<(&mut Flyer, &mut Transform)>,
) {
    let jumps = [KeyCode::Digit1, KeyCode::Digit2, KeyCode::Digit3, KeyCode::Digit4];
    for (n, key) in jumps.into_iter().enumerate() {
        if keys.just_pressed(key)
            && let (Some(b), Ok((mut flyer, mut t))) = (lab.benches.get(n), camera.single_mut())
        {
            let (back, up, across) = b.bench.view();
            let c = b.centre.as_vec3() + Vec3::X * across;
            flyer.aim(&mut t, c + Vec3::new(0.0, up, back), c + Vec3::new(0.0, 0.7, 0.0));
        }
    }
    if keys.just_pressed(KeyCode::KeyV) {
        lab.flow_view = !lab.flow_view;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.reset = true;
    }
    for key in keys.get_just_pressed() {
        for b in &mut lab.benches {
            b.bench.key(*key);
        }
    }
    for b in &mut lab.benches {
        b.bench.held(&keys);
    }
}

/// Rewrites the panel from the nearest bench, and the key list.
pub(super) fn refresh(
    lab: Res<Lab>,
    camera: Query<&Transform, With<Flyer>>,
    mut panel: Query<&mut Text, (With<Panel>, Without<Help>)>,
    mut help: Query<&mut Text, (With<Help>, Without<Panel>)>,
) {
    let at = camera.single().map_or(DVec3::ZERO, |t| t.translation.as_dvec3());
    let Some(n) = lab.nearest(at) else { return };
    let Some(b) = lab.benches.get(n) else { return };
    let mut out = format!("{} bench ({})   t = {:.3} s\n\n", b.bench.title(), n + 1, lab.time);
    b.bench.panel(&lab.world, &mut out);
    let out = super::legend::ascii(&out);
    for mut text in &mut panel {
        text.0.clone_from(&out);
    }
    let mut keys = format!("{}\n{LAB_KEYS}", b.bench.help());
    if lab.flow_view {
        keys = super::legend::ascii(&format!("{LEGEND}\n\n{keys}"));
    }
    for mut text in &mut help {
        if text.0 != keys {
            text.0.clone_from(&keys);
        }
    }
}
