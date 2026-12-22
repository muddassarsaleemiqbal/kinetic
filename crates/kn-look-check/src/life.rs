//! What is drawn, counted (CK-7): a bench built again and again must end with as much as it began with, and no picture
//! may have less than the one before and the one after.

use bevy::prelude::*;

use crate::finding::{Book, Finding};

pub(crate) fn count(
    mut book: ResMut<Book>,
    drawn: Query<(), With<Mesh3d>>,
    meshes: Res<Assets<Mesh>>,
    paints: Res<Assets<StandardMaterial>>,
) {
    let frame = book.frame;
    book.write(&Finding::Count { frame, drawn: drawn.iter().count(), meshes: meshes.len(), paints: paints.len() });
    book.frame += 1;
}
