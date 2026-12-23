//! Every drawn mesh against where its lab put it (CK-4), both in `f64`.

use bevy::prelude::*;
use kn_shell::camera::Flyer;
use kn_shell::haze::Veil;
use kn_shell::{Before, Leap, Moment, Placed, Stage};

use crate::finding::Book;

/// How far off a mesh may be: this, m, and this share of its distance from the camera; and in its turn, rad (0.001°).
const OFF: (f64, f64, f64) = (5e-5, 1e-6, 1.75e-5);
/// What single precision rounds off a place, over how far it is from the stage's anchor: for a frame after the camera is
/// put down somewhere else, that is still where it was.
const ROUNDS: f64 = 1.2e-7;

/// A drawn mesh that is no part of another, but for the haze, which is made where it is seen.
type Root = (With<Mesh3d>, Without<ChildOf>, Without<Veil>);

/// What says where a thing is.
type Told<'a> = (&'a Placed, &'a Before, &'a Leap);

pub(crate) fn stand(
    mut book: ResMut<Book>,
    (stage, moment): (Res<Stage>, Res<Moment>),
    camera: Query<&Flyer>,
    drawn: Query<(Entity, &GlobalTransform, Option<Told>), Root>,
) {
    let eye = camera.iter().next().map(|f| f.eye).unwrap_or_default();
    for (entity, seen, told) in &drawn {
        let Some((now, before, leap)) = told else {
            book.fault("CK-4", format!("{entity} is drawn at {} and nothing placed it", seen.translation()));
            continue;
        };
        let want = moment.of(before.0, *now, *leap);
        let off = (stage.lab(seen.translation()) - want.position).length();
        let turned = seen.rotation().as_dquat().normalize().angle_between(want.rotation.normalize());
        let (least, share, turn) = OFF;
        // A mesh with no size on an axis has no turn to read.
        let flat = want.scale.min_element() <= 0.0;
        let rounds = ROUNDS * seen.translation().as_dvec3().length();
        if off > least + rounds + share * (want.position - eye).length() || (turned > turn && !flat) {
            let what = format!("{entity} is {off:.6} m and {turned:.6} rad from where it was put, {}", want.position);
            book.fault("CK-4", what);
        }
    }
}
