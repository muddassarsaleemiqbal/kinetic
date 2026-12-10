//! The spawn menu: a button for each demo, each with its key; F throws a steel ball, R resets.

use bevy::picking::hover::Hovered;
use bevy::prelude::*;
use bevy::text::FontSize;
use bevy::ui::Pressed;
use bevy::ui_widgets::{Activate, Button};
use kn_math::DVec3;

use super::demos::{self, Demo};
use super::sim::Lab;
use crate::labs::camera::{Flyer, spot_ahead};

/// A menu button and the demo it makes.
#[derive(Component)]
pub(super) struct Item(Demo);

const IDLE: Color = Color::srgba(0.1, 0.11, 0.13, 0.8);
const HOVER: Color = Color::srgba(0.2, 0.24, 0.3, 0.9);
const PRESSED: Color = Color::srgba(0.35, 0.42, 0.5, 0.95);

pub(super) fn spawn(mut commands: Commands) {
    let font = TextFont { font_size: FontSize::Px(14.0), ..default() };
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            top: px(140.0),
            left: px(8.0),
            flex_direction: FlexDirection::Column,
            row_gap: px(3.0),
            ..default()
        })
        .with_children(|menu| {
            menu.spawn((Text::new("Spawn"), font.clone(), TextColor(Color::srgb(0.95, 0.85, 0.5))));
            for demo in Demo::ALL {
                menu.spawn((
                    Button,
                    Item(demo),
                    Hovered::default(),
                    Node { width: px(170.0), padding: UiRect::axes(px(8.0), px(3.0)), ..default() },
                    BackgroundColor(IDLE),
                ))
                .with_child((Text::new(format!("{}  {}", demo.key_name(), demo.label())), font.clone()))
                .observe(clicked);
            }
            menu.spawn((
                Text::new("F throw ball   R reset\nWASD fly  Q/E down/up\nShift fast  right mouse look\nF3 overlay"),
                font.clone(),
                TextColor(Color::srgba(1.0, 1.0, 1.0, 0.75)),
                BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.45)),
            ));
        });
}

/// Clicking a button makes its demo in front of the camera.
fn clicked(activate: On<Activate>, items: Query<&Item>, mut lab: ResMut<Lab>, camera: Query<&Transform, With<Flyer>>) {
    let spot = camera.single().map(spot_ahead).unwrap_or(Vec3::ZERO);
    if let Ok(item) = items.get(activate.entity) {
        demos::spawn(&mut lab, item.0, spot.as_dvec3());
    }
}

/// Shades each button as the pointer hovers and presses it.
pub(super) fn buttons(mut items: Query<(&Hovered, Has<Pressed>, &mut BackgroundColor), With<Item>>) {
    for (hovered, pressed, mut colour) in &mut items {
        let shade = if pressed {
            PRESSED
        } else if hovered.0 {
            HOVER
        } else {
            IDLE
        };
        if colour.0 != shade {
            colour.0 = shade;
        }
    }
}

/// The demos' keys, the throw and the reset.
pub(super) fn keys(keys: Res<ButtonInput<KeyCode>>, mut lab: ResMut<Lab>, camera: Query<&Transform, With<Flyer>>) {
    let Ok(t) = camera.single() else { return };
    for demo in Demo::ALL {
        if keys.just_pressed(demo.key()) {
            demos::spawn(&mut lab, demo, spot_ahead(t).as_dvec3());
        }
    }
    if keys.just_pressed(KeyCode::KeyF) {
        let from: DVec3 = (t.translation + *t.forward() * 1.0).as_dvec3();
        demos::throw(&mut lab, from, t.forward().as_dvec3());
    }
    if keys.just_pressed(KeyCode::KeyR) {
        lab.reset = true;
    }
}
