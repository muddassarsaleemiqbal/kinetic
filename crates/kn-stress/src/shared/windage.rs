//! The wind on the vehicles at full detail: each one's outline as 64 panels (`air-water.md` §2.4), in the air at its own
//! place, the turbulence over its own length in it.

use kn_atmo::wind::Orography;
use kn_atmo::{Air, AtmoQuery, sample_atmo};
use kn_couple_air_water::{AeroBody, Medium};
use kn_physics::World;
use kn_units::{Meters, Seconds};

use super::vehicles::Vehicle;
use crate::air_water::skin;

/// The vehicles' panels.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Windage {
    bodies: Vec<(AeroBody, Meters)>,
}

impl Windage {
    /// Panels on each of `vehicles`.
    pub(super) fn new(vehicles: &[Vehicle]) -> Self {
        let panelled =
            |v: &Vehicle| (AeroBody::new(v.body, skin(v.size, [7, 2, 2]), Vec::new()), Meters::new(v.size.x));
        Self { bodies: vehicles.iter().map(panelled).collect() }
    }

    /// The wind's loads for the coming step in `air` over a site at `ground` above the sea, at time `now`.
    pub(super) fn load(&mut self, world: &mut World, air: &Air<'_>, ground: Meters, now: Seconds) {
        for (body, span) in &mut self.bodies {
            let Some(pose) = world.pose(body.body) else { continue };
            let query = AtmoQuery {
                pos: pose.position + kn_math::DVec3::Y * ground.value(),
                terrain_y: ground,
                orography: Orography::default(),
                char_span: *span,
                exclude_emitter: None,
            };
            let here = sample_atmo(air, &query, now);
            let medium = Medium {
                wind: here.wind_vel,
                density: here.density,
                viscosity: here.dynamic_viscosity,
                sound: here.speed_of_sound,
            };
            let _ = body.load(world, &medium);
        }
    }
}
