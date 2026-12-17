//! The camera's subject: the bench's machines, the heaviest of its bodies, one of which the camera can be carried
//! with as it drives (`F` steps through them and back to a free camera). The camera keeps its place and its look
//! relative to the machine, so it can still be flown about it (`docs/decisions.md` §270).

use bevy::prelude::*;
use kn_physics::BodyId;
use kn_shell::camera::Flyer;

use crate::extent;
use crate::ground::GroundLook;
use crate::sim::Lab;

#[cfg(test)]
mod tests;

/// A body is one of the bench's machines when it weighs at least this share of the heaviest: the dozers' 40 t hulls
/// and the vehicles' 2 t bodies, not their light parts.
const HEAVY: f64 = 0.5;
/// How far a subject is framed from: the camera this far back and half of it up, m.
pub(crate) const FRAME: f32 = 16.0;

/// The bench's machines and the one the camera is carried with.
#[derive(Resource, Default)]
pub(crate) struct Follow {
    subjects: Vec<BodyId>,
    /// The subject followed, by its place in `subjects`.
    on: Option<usize>,
    /// Where it was when the camera was last carried.
    last: Option<Vec3>,
}

impl Follow {
    /// The bench just built, with `bodies` and their masses: its machines, and the first followed where `follow`.
    pub(crate) fn start(&mut self, bodies: &[(BodyId, f64)], follow: bool) {
        self.subjects = subjects(bodies);
        self.on = if follow && !self.subjects.is_empty() { Some(0) } else { None };
        self.last = None;
    }

    /// The body followed.
    pub(crate) fn subject(&self) -> Option<BodyId> {
        self.subjects.get(self.on?).copied()
    }

    /// The panel's line.
    pub(crate) fn describe(&self) -> String {
        match self.on {
            Some(i) => format!("camera on machine {} of {} (F: next)", i + 1, self.subjects.len()),
            None if self.subjects.is_empty() => "camera free".to_owned(),
            None => format!("camera free (F: follow one of {} machines)", self.subjects.len()),
        }
    }
}

/// Of `bodies` and their masses, the machines: those at least [`HEAVY`] of the heaviest, in their order.
pub(crate) fn subjects<T: Copy>(bodies: &[(T, f64)]) -> Vec<T> {
    let heaviest = bodies.iter().map(|b| b.1).fold(0.0, f64::max);
    bodies.iter().filter(|b| heaviest > 0.0 && b.1 >= HEAVY * heaviest).map(|b| b.0).collect()
}

/// The subject after `on` of `n`: the first, each in turn, then none (a free camera), round again.
pub(crate) fn next(on: Option<usize>, n: usize) -> Option<usize> {
    match on {
        None if n > 0 => Some(0),
        Some(i) if i + 1 < n => Some(i + 1),
        _ => None,
    }
}

/// Where the camera frames `target` from: back along z and up, as the bench's first look.
pub(crate) fn eye(target: Vec3, size: f32) -> Vec3 {
    target + Vec3::new(0.0, 0.5 * size, 0.9 * size)
}

/// `F` steps the subject; the camera is carried by as far as its subject moved since the last frame, so the machine
/// stays where it was in the view however far it drives; and the ground's focus is set to the subject, or to the
/// ground ahead of a free camera.
pub(crate) fn carry(
    keys: Res<ButtonInput<KeyCode>>,
    lab: Res<Lab>,
    mut follow: ResMut<Follow>,
    mut look: ResMut<GroundLook>,
    mut camera: Query<(&mut Flyer, &mut Transform)>,
) {
    if !lab.drawn {
        return;
    }
    let Ok((mut flyer, mut t)) = camera.single_mut() else { return };
    let at = |b: BodyId| lab.site.world.pose(b).map(|p| p.position.as_vec3());
    if keys.just_pressed(KeyCode::KeyF) {
        follow.on = next(follow.on, follow.subjects.len());
        follow.last = None;
        if let Some(p) = follow.subject().and_then(at) {
            flyer.aim(&mut t, eye(p, FRAME), p);
        }
    }
    let now = follow.subject().and_then(at);
    t.translation = carried(t.translation, follow.last, now);
    follow.last = now;
    let subject = follow.subject().and_then(|b| lab.site.world.pose(b)).map(|p| [p.position.x, p.position.z]);
    look.focus = subject.unwrap_or_else(|| extent::ahead(t.translation, *t.forward()));
}

/// The camera at `camera`, carried by as far as its subject moved from `last` to `now`; left where it is when either
/// is unknown (nothing followed, or the first frame of a subject).
pub(crate) fn carried(camera: Vec3, last: Option<Vec3>, now: Option<Vec3>) -> Vec3 {
    match (last, now) {
        (Some(last), Some(now)) => camera + (now - last),
        _ => camera,
    }
}
