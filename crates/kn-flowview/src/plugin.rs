//! The flow view's plugin: the material and its shader, embedded in the binary.

use bevy::asset::embedded_asset;
use bevy::pbr::MaterialPlugin;
use bevy::prelude::*;

use crate::FlowMaterial;

/// Registers the flow view's material and its shader.
pub struct FlowViewPlugin;

impl Plugin for FlowViewPlugin {
    fn build(&self, app: &mut App) {
        embedded_asset!(app, "flow.wesl");
        app.add_plugins(MaterialPlugin::<FlowMaterial>::default());
    }
}
