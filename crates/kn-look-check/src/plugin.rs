//! The checks' place in a run.

use std::fs::File;

use bevy::camera::visibility::NoFrustumCulling;
use bevy::platform::collections::HashSet;
use bevy::prelude::*;
use kn_shell::Stage;

use crate::finding::Book;
use crate::{life, mesh, nowhere, pose, search};

/// Checks every picture and writes what it finds to a file.
pub struct LookCheckPlugin(pub String);

impl Plugin for LookCheckPlugin {
    fn build(&self, app: &mut App) {
        match File::create(&self.0) {
            Ok(file) => {
                app.insert_resource(Book::new(file)).init_resource::<search::Searched>().add_systems(
                    Last,
                    (whole, pose::stand, nowhere::told, search::planes, life::count)
                        .chain()
                        .run_if(resource_exists::<Stage>),
                );
            }
            // The file missing tells its reader.
            Err(e) => eprintln!("kn-look-check: cannot write {}: {e}", self.0),
        }
    }
}

/// Every drawn mesh that was made or changed since the last picture is whole. (Bevy keeps empty ones of its own that
/// nothing draws.)
fn whole(
    mut book: ResMut<Book>,
    mut changed: MessageReader<AssetEvent<Mesh>>,
    meshes: Res<Assets<Mesh>>,
    drawn: Query<&Mesh3d>,
) {
    let new = changed.read().filter_map(|event| match event {
        AssetEvent::Added { id } | AssetEvent::Modified { id } => Some(*id),
        _ => None,
    });
    let new: HashSet<_> = new.collect();
    if new.is_empty() {
        return;
    }
    let worn: HashSet<_> = drawn.iter().map(|m| m.0.id()).filter(|id| new.contains(id)).collect();
    for id in &worn {
        if let Some(what) = meshes.get(*id).and_then(mesh::wrong) {
            book.fault("CK-3", format!("{id} {what}"));
        }
    }
}

/// Draws everything, in view or not (CK-8): the picture must be the same as without.
pub struct UncullPlugin;

impl Plugin for UncullPlugin {
    fn build(&self, app: &mut App) {
        app.register_required_components::<Mesh3d, NoFrustumCulling>();
    }
}

#[cfg(test)]
mod tests;
