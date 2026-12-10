//! The physics lab: the rigid-body core (`kn-physics`) in a world of its own, to be played with.
//!
//! - **Camera:** WASD to fly, the right mouse button held to look, Q and E down and up, Shift to go faster.
//! - **Spawn menu** (buttons, or their keys): boxes, spheres, a stack, a 50-link chain, a rope bridge, a hinged
//!   door, a pendulum, a loaded boom with its root stress live, a beam that breaks, a three-stage gear train, and
//!   1,000 boxes. Each appears on the ground in front of the camera. F throws a steel ball; R resets.
//! - **Fixed step:** the solver steps at its own fixed rate; each body is drawn between its last two steps.
//! - **Readouts:** the HUD shows the boom's root stress and each gear shaft's speed and torque, read from the
//!   solver; the performance overlay (F3) shows the physics step time.
//!
//! Every body is drawn from the same shape the solver collides and weighs (plan, section 15): mass, centre of mass
//! and inertia come from the shape and its material; nothing is typed in.

mod demos;
mod gears;
mod hud;
mod look;
mod menu;
mod sim;

use bevy::prelude::*;

use super::camera;

/// The physics lab.
pub(crate) struct PhysicsLabPlugin;

impl Plugin for PhysicsLabPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(sim::Lab::new())
            .init_resource::<look::Looks>()
            .add_systems(Startup, (camera::spawn, menu::spawn, hud::spawn, sim::spawn_light))
            .add_systems(
                Update,
                (camera::fly, (menu::buttons, menu::keys, sim::reset).chain(), sim::draw_new, sim::step, hud::refresh)
                    .chain(),
            );
    }
}
