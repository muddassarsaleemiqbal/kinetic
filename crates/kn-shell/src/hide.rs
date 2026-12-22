//! `F4` clears the picture: every panel, menu and reading goes and comes back; the build stamp stays (plan, R14).

use bevy::prelude::*;

use crate::stamp::Stamped;

/// A panel hidden by `F4`, and how it was laid out before.
#[derive(Component)]
pub(crate) struct Hidden(Display);

/// A panel `F4` may hide and has not: a root of its own, and not the build stamp.
type Panel = (Without<ChildOf>, Without<Stamped>, Without<Hidden>);

/// Hides every panel while `F4` has it so, those made since too, and puts each back as it was.
pub(crate) fn hide(
    mut commands: Commands,
    keys: Res<ButtonInput<KeyCode>>,
    mut clear: Local<bool>,
    mut shown: Query<(Entity, &mut Node), Panel>,
    mut hidden: Query<(Entity, &mut Node, &Hidden)>,
) {
    if keys.just_pressed(KeyCode::F4) {
        *clear = !*clear;
    }
    if *clear {
        for (entity, mut node) in &mut shown {
            commands.entity(entity).insert(Hidden(node.display));
            node.display = Display::None;
        }
    } else {
        for (entity, mut node, was) in &mut hidden {
            node.display = was.0;
            commands.entity(entity).remove::<Hidden>();
        }
    }
}
