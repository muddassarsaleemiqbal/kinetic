//! Point and read, for any lab: the ray under the pointer, and a reading shown beside it.

use bevy::prelude::*;
use bevy::text::FontSize;
use bevy::window::{CursorLeft, CursorMoved, PrimaryWindow};
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use crate::Stage;
use crate::camera::Flyer;

/// The reading beside the pointer.
#[derive(Component)]
pub struct Tip;

/// A reading's room across, pixels: it goes to the pointer's left where there is less to its right.
const ROOM: f32 = 340.0;

/// Spawns the reading, hidden.
pub fn spawn(mut commands: Commands) {
    commands.spawn((
        Tip,
        Text::new(""),
        TextFont { font_size: FontSize::Px(13.0), ..default() },
        TextColor(Color::srgb(1.0, 1.0, 0.92)),
        // Over the panel, whose lines would else show through it, and no wider than the room looked for.
        BackgroundColor(Color::srgb(0.05, 0.05, 0.1)),
        GlobalZIndex(1),
        Node { position_type: PositionType::Absolute, max_width: px(ROOM), padding: UiRect::all(px(5.0)), ..default() },
        Visibility::Hidden,
    ));
}

/// Where the pointer is over the window, followed from the window system's own pointer messages, which a person's mouse
/// and the agent player's both make; and the reading beside it.
#[derive(bevy::ecs::system::SystemParam)]
pub struct Pointer<'w, 's> {
    moved: MessageReader<'w, 's, CursorMoved>,
    left: MessageReader<'w, 's, CursorLeft>,
    last: Local<'s, Option<Vec2>>,
    stage: Res<'w, Stage>,
    window: Query<'w, 's, &'static Window, With<PrimaryWindow>>,
    camera: Query<'w, 's, (&'static Camera, &'static GlobalTransform), With<Flyer>>,
    tip: Query<'w, 's, (&'static mut Text, &'static mut Node, &'static mut Visibility), With<Tip>>,
}

impl Pointer<'_, '_> {
    /// The ray under the pointer, from the eye: its origin and its direction, in the lab's coordinates.
    pub fn ray(&mut self) -> Option<(DVec3, DVec3)> {
        if let Some(m) = self.moved.read().last() {
            *self.last = Some(m.position);
        }
        if self.left.read().last().is_some() {
            *self.last = None;
        }
        let (camera, at) = self.camera.single().ok()?;
        let ray = camera.viewport_to_world(at, (*self.last)?).ok()?;
        Some((self.stage.lab(ray.origin), ray.direction.as_vec3().as_dvec3()))
    }

    /// Shows `reading` beside the pointer, on whichever side has room, or nothing.
    pub fn say(&mut self, reading: Option<String>) {
        let Ok((mut text, mut node, mut seen)) = self.tip.single_mut() else { return };
        let width = self.window.single().map_or(0.0, Window::width);
        let shown = reading.filter(|r| !r.is_empty()).map(|r| crate::text::ascii(&r)).zip(*self.last);
        let Some((reading, at)) = shown else {
            seen.set_if_neq(Visibility::Hidden);
            return;
        };
        if text.0 != reading {
            text.0 = reading;
        }
        let left = if at.x > width - ROOM { at.x - ROOM + 10.0 } else { at.x + 18.0 };
        node.left = px(left);
        node.top = px(at.y + 18.0);
        seen.set_if_neq(Visibility::Inherited);
    }
}

/// Where a ray meets a shape, by its bounding box (a cylinder's or capsule's along local x).
#[must_use]
pub fn hit_shape((origin, dir): (DVec3, DVec3), shape: Shape, at: DVec3, rotation: DQuat) -> Option<f64> {
    let half = match shape {
        Shape::Box { half_extents } | Shape::RoundBox { half_extents, .. } => half_extents,
        Shape::Sphere { radius } => return hit_sphere((origin, dir), at, radius.value()),
        Shape::Capsule { half_length, radius } => {
            let r = radius.value();
            DVec3::new(half_length.value() + r, r, r)
        }
        Shape::Cylinder { half_length, radius } => DVec3::new(half_length.value(), radius.value(), radius.value()),
        Shape::Wedge { .. } => shape.local_half_extents(),
    };
    let inv = rotation.inverse();
    let (o, d) = (inv * (origin - at), inv * dir);
    let half = half.max(DVec3::splat(0.015));
    let (mut near, mut far) = (f64::NEG_INFINITY, f64::INFINITY);
    for (o, d, h) in [(o.x, d.x, half.x), (o.y, d.y, half.y), (o.z, d.z, half.z)] {
        if d.abs() < 1e-12 {
            if o.abs() > h {
                return None;
            }
            continue;
        }
        let (a, b) = ((-h - o) / d, (h - o) / d);
        near = near.max(a.min(b));
        far = far.min(a.max(b));
    }
    (near <= far && far > 0.0).then_some(near)
}

/// Where a ray meets a sphere.
#[must_use]
pub fn hit_sphere((origin, dir): (DVec3, DVec3), centre: DVec3, r: f64) -> Option<f64> {
    let oc = origin - centre;
    let b = oc.dot(dir);
    let c = oc.length_squared() - r * r;
    let disc = b * b - c;
    (disc >= 0.0).then(|| -b - kn_math::det::sqrt(disc))
}
