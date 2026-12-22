//! The wind on vehicles at full detail: each one's outline as 64 panels (`air-water.md` §2.4), in the air at its own
//! place, the turbulence over its own length in it, and the lie of the land round it ([`kn_couple_weather::lie`]).

use kn_atmo::{Air, AtmoQuery, sample_atmo};
use kn_couple_air_water::{AeroBody, Medium};
use kn_couple_weather::{Lie, lie};
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_terrain::Terrain;
use kn_units::{Meters, Seconds};

use crate::air_water::skin;

/// How many steps apart the land round a vehicle is read: a quarter of a second.
const READ: u64 = 60;

/// The vehicles' panels.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct Windage {
    bodies: Vec<(AeroBody, Meters, Lie)>,
}

impl Windage {
    /// Panels on each of `vehicles`: its body and its outline, m.
    pub(crate) fn new(vehicles: impl Iterator<Item = (BodyId, DVec3)>) -> Self {
        let panelled = |(body, size): (BodyId, DVec3)| {
            let mut aero = AeroBody::new(body, skin(size, [7, 2, 2]), Vec::new());
            aero.over_road(DVec3::X, DVec3::Y);
            (aero, Meters::new(size.x), Lie::default())
        };
        Self { bodies: vehicles.map(panelled).collect() }
    }

    /// The wind's loads for the coming step, number `step` at time `now`, in `air` over the site's `terrain`, whose zero lies at `ground` above the sea.
    pub(crate) fn load(
        &mut self,
        world: &mut World,
        (air, terrain): (&Air<'_>, &Terrain),
        ground: Meters,
        (step, now): (u64, Seconds),
    ) {
        for (body, span, land) in &mut self.bodies {
            let Some(pose) = world.pose(body.body) else { continue };
            if step.is_multiple_of(READ) {
                *land = lie(terrain.world(), pose.position, air.wind10);
            }
            let query = AtmoQuery {
                pos: pose.position + DVec3::Y * ground.value(),
                terrain_y: ground + land.ground,
                orography: land.shape,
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
            body.above(world, |_| Some(Meters::new(0.0)));
            let _ = body.load(world, &medium);
        }
    }
}
