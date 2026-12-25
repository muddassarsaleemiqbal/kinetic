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

/// Every mesh is whole when it is first drawn, and again when it is changed. One made long before something wears it is
/// looked at when it does. (Bevy keeps empty ones of its own that nothing draws.)
fn whole(
    mut book: ResMut<Book>,
    mut changed: MessageReader<AssetEvent<Mesh>>,
    mut looked: Local<HashSet<AssetId<Mesh>>>,
    meshes: Res<Assets<Mesh>>,
    drawn: Query<&Mesh3d>,
) {
    for event in changed.read() {
        if let AssetEvent::Added { id } | AssetEvent::Modified { id } | AssetEvent::Removed { id } = event {
            looked.remove(id);
        }
    }
    for id in drawn.iter().map(|m| m.0.id()) {
        // One still being read is looked at once it is there.
        let Some(mesh) = meshes.get(id).filter(|_| looked.insert(id)) else { continue };
        if let Some(what) = mesh::wrong(mesh) {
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
