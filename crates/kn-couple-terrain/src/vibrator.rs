//! A vibratory roller's drum on the ground (`terrain.md` §3.7): a rigid wheel on the soil ([`Shoe`]) that an eccentric shakes
//! ([`Shaking`]), so that it sinks, and packs what is laid under it, by its blows rather than by its weight.
//!
//! Its spring is the soil's down to [`REACHES`], the nearer the more, each layer as stiff as it is packed
//! ([`kn_terrain_soil::packed_modulus`]): a lift on hard ground is felt as stiff before it is.

use kn_math::DVec3;
use kn_physics::{BodyId, JointError, World};
use kn_terrain::Commit;
use kn_terrain_soil::packed_modulus;
use kn_terrain_tool::{Bed, Drum, Shaking};
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, Pascals, RadiansPerSecond};

use crate::Shoe;

/// How deep a heavy drum feels the ground, in 40 µm units, 1 m: 0.8 to 1.2 m is measured under 10 to 12 t rollers (Mooney & Rinehart, "Field monitoring of
/// roller vibration during compaction of subgrade soil", *J. Geotech. Geoenviron. Eng.* 133, 2007).
const REACHES: i64 = 25_000;
/// The slices the ground is read in, their middles in tenths of that and what each weighs, and the places across the drum.
const SLICES: [(i64, f64); 5] = [(1, 0.9), (3, 0.7), (5, 0.5), (7, 0.3), (9, 0.1)];
const ACROSS: [f64; 4] = [-0.375, -0.125, 0.125, 0.375];
/// What rock under the soil counts as: a modulus, Pa, and a density, kg/m³ (weathered rock's).
const ROCK: (f64, f64) = (500e6, 2_300.0);
/// How fast the load the shaking takes for the drum's follows its shoe's, 1/s.
const FOLLOWS: f64 = 4.0;

/// How stiff, Pa, and how dense the ground at `cell` is just under `height`: fill as it is packed, a kind's bank otherwise, and rock as firm as any soil gets.
fn soil(ground: &Ground, cell: CellPos, height: i64) -> (f64, f64) {
    if let Some(layer) = ground.fill_at(cell, height) {
        return (packed_modulus(layer.kind, layer.density()).value(), layer.density().value());
    }
    ground.kind_at(cell, height).map_or(ROCK, |kind| {
        let bank = kind.params().bank_density;
        (packed_modulus(kind, bank).value(), bank.value())
    })
}

/// A drum that shakes on the ground.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Vibrator {
    shoe: Shoe,
    shaking: Shaking,
    load: f64,
}

impl Vibrator {
    /// `drum` on the frame `body`, its axle at `local` along the body's `z`, numbered `id` in the terrain's commits, standing with `load` on it.
    ///
    /// # Errors
    ///
    /// The world's refusal of a row.
    pub fn new(
        world: &mut World,
        (body, id): (BodyId, u32),
        local: DVec3,
        drum: Drum,
        load: Newtons,
    ) -> Result<Self, JointError> {
        let shoe = Shoe::wheel(world, (body, id), local, [drum.radius, drum.width])?;
        Ok(Self { shoe, shaking: Shaking::new(drum), load: load.value() })
    }

    /// Its wheel on the soil.
    #[must_use]
    pub const fn shoe(&self) -> &Shoe {
        &self.shoe
    }

    /// Its shaking.
    #[must_use]
    pub const fn shaking(&self) -> &Shaking {
        &self.shaking
    }

    /// The soil it feels under it on `ground`: springs one under another, the topmost weighing most and one at [`REACHES`]
    /// nothing. `None` over the map's edge.
    #[must_use]
    pub fn bed(&self, world: &World, ground: &Ground) -> Option<Bed> {
        let place = self.shoe.place(world)?;
        let across = place.rotation * DVec3::Z * self.shaking.drum().width.value();
        let (mut gives, mut weighs, mut all) = (0.0, 0.0, 0.0);
        for part in ACROSS {
            let at = place.position + across * part;
            let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
            let top = ground.solid_units(cell);
            for (tenths, share) in SLICES {
                let (modulus, density) = soil(ground, cell, top - tenths * REACHES / 10);
                gives += share / modulus;
                weighs += share * density;
                all += share;
            }
        }
        (all > 0.0)
            .then(|| Bed { modulus: Pascals::new(all / gives), density: KilogramsPerCubicMeter::new(weighs / all) })
    }

    /// Before the world's step: its rows from `ground`, its eccentric turning at `speed`. False where the world refused a row.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground, speed: RadiansPerSecond) -> bool {
        let dt = world.settings().step;
        let now = self.shoe.force(world).map_or(0.0, |f| f.value());
        self.load += (now - self.load) * (FOLLOWS * dt.value()).min(1.0);
        if let Some(bed) = self.bed(world, ground) {
            self.shaking.step(&bed, Newtons::new(self.load), speed, dt);
        }
        let blow = self.shaking.blow().map_or(0.0, |f| f.value());
        self.shoe.pound(if self.load > 0.0 { blow / self.load } else { 1.0 });
        self.shoe.prepare(world, ground)
    }

    /// After it: its rut and its kneading as the terrain's commits.
    #[must_use]
    pub fn commits(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        self.shoe.commits(world, ground)
    }
}
