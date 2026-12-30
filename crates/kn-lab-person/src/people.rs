//! The people of a scene as it is played, some of whom are one body there, seen from afar: drawn as people, and a change of theirs over a
//! third of a second (decisions §1622).

use bevy::prelude::{Resource, Single};
use kn_couple_person::afar::Fade;
use kn_physics::{BodyId, Pose, Shape};
use kn_shell::camera::Flyer;
use kn_stress::person::{Seen, Site};

use crate::sim::LabRes;

/// How each of them was seen last, in the scene's order.
#[derive(Resource, Default)]
pub(crate) struct People(Vec<Option<Last>>);

/// Somebody as they were seen last.
struct Last {
    afar: bool,
    poses: [Pose; 15],
    fade: Option<Fade>,
}

/// Somebody drawn segment by segment in place of `bodies`: their number, those, and the segments.
pub(crate) struct Drawn {
    pub(crate) number: usize,
    pub(crate) bodies: Vec<BodyId>,
    pub(crate) segments: Vec<(Shape, Pose)>,
}

impl People {
    /// Who is to be drawn segment by segment, `dt` seconds after the last time: whoever is one body, and whoever changes just now. The others' bodies
    /// are where they are seen.
    pub(crate) fn see(&mut self, site: &Site, dt: f64) -> Vec<Drawn> {
        let now = site.seen();
        self.0.resize_with(now.len(), || None);
        let each = self.0.iter_mut().zip(now).enumerate();
        each.filter_map(|(number, (last, now))| {
            let Some(Seen { afar, bodies, shapes, poses }) = now else {
                *last = None;
                return None;
            };
            let mut fade = match last.take() {
                Some(l) if l.afar != afar => Fade::between(&l.poses, &poses),
                Some(l) => l.fade,
                None => None,
            };
            let changing = fade.as_mut().and_then(|f| f.on(dt, &poses));
            let seen = changing.unwrap_or(poses);
            *last = Some(Last { afar, poses: seen, fade: fade.filter(|_| changing.is_some()) });
            let segments = shapes.into_iter().zip(seen).collect();
            (afar || changing.is_some()).then_some(Drawn { number, bodies, segments })
        })
        .collect()
    }
}

/// Whoever is near the camera is whole.
pub(crate) fn watch(mut lab: bevy::prelude::ResMut<LabRes>, camera: Option<Single<&Flyer>>) {
    if let Some(camera) = camera {
        lab.0.site.watch_from(camera.eye);
    }
}
