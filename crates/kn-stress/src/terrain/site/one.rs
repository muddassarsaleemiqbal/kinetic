//! A terrain scene: a multibody world and the works in it.

use std::time::Instant;

use kn_couple_terrain::{Boulders, Rooted};
use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{CellPos, Design};
use kn_units::{Coulombs, Meters};

use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;
use crate::terrain::wells::Pump;

use super::{Machine, SiteSplit, Works, ms};

/// A terrain scene: a multibody world and the works in it.
pub struct Site {
    /// The multibody world.
    pub world: World,
    works: Works,
}

impl core::ops::Deref for Site {
    type Target = Works;

    fn deref(&self) -> &Works {
        &self.works
    }
}

impl core::ops::DerefMut for Site {
    fn deref_mut(&mut self) -> &mut Works {
        &mut self.works
    }
}

impl Site {
    /// Its bodies, to load, over its terrain, to read.
    pub(crate) fn over(&mut self) -> (&mut World, &Terrain) {
        (&mut self.world, self.works.terrain())
    }

    /// A site of `world` and `terrain` under `weather`, worked by `machines`.
    #[must_use]
    pub fn new(world: World, terrain: Terrain, weather: Weather, machines: Vec<Box<dyn Machine>>) -> Self {
        Self { world, works: Works::new(terrain, weather, machines) }
    }

    /// Where its machines that say so are on the ground (east, south), in their order ([`Machine::place`]).
    pub fn places(&self) -> impl Iterator<Item = (Meters, Meters)> + '_ {
        self.works.machines.iter().filter_map(|m| m.place(&self.world))
    }

    /// A lightning flash on what stands at `at` ([`Works::strike`]).
    pub fn strike(&mut self, at: (Meters, Meters), charge: Coulombs, pick: u64) -> bool {
        self.works.strike(&self.world, at, charge, pick)
    }

    /// The same site keeping only the ground near its machines made ([`Works::streaming`]).
    #[must_use]
    pub fn streaming(self, drift: f64) -> Self {
        Self { works: self.works.streaming(drift), ..self }
    }

    /// The same site, its weather's front moving east at `drift` m/s.
    #[must_use]
    pub fn drifting(self, drift: f64) -> Self {
        Self { works: self.works.drifting(drift), ..self }
    }

    /// The same site with dust in its air ([`Works::dusty`]).
    #[must_use]
    pub fn dusty(self, wind: DVec3) -> Self {
        Self { works: self.works.dusty(wind), ..self }
    }

    /// The same site, `placed` loose soil having been laid on its ground from no bank when it was built.
    #[must_use]
    pub fn with_placed(self, placed: Ledger) -> Self {
        Self { works: self.works.with_placed(placed), ..self }
    }

    /// The same site, its water running ([`Works::draining`]).
    #[must_use]
    pub fn draining(self, x: Meters, z: Meters) -> Self {
        Self { works: self.works.draining(x, z), ..self }
    }

    /// The same site with water let out on it ([`Works::pouring`]).
    #[must_use]
    pub fn pouring(self, cell: CellPos, each: u32) -> Self {
        Self { works: self.works.pouring(cell, each), ..self }
    }

    /// The same site on ground with water in it ([`Works::watered`]).
    #[must_use]
    pub fn watered(self, at: (Meters, Meters), table: Meters, pumps: Vec<Pump>) -> Self {
        Self { works: self.works.watered(at, table, pumps), ..self }
    }

    /// The same site, what its bank lacks having been carted off as it was built ([`Works::carted`]).
    #[must_use]
    pub fn carted(self) -> Self {
        Self { works: self.works.carted(), ..self }
    }

    /// The same site with `boulders` in its ground ([`Works::stony`]).
    #[must_use]
    pub fn stony(self, boulders: Boulders) -> Self {
        Self { works: self.works.stony(boulders), ..self }
    }

    /// The same site, to be worked to `design` ([`Works::to_design`]).
    #[must_use]
    pub fn to_design(self, design: Option<Design>) -> Self {
        Self { works: self.works.to_design(design), ..self }
    }

    /// The same site with tree `roots` in its ground ([`Works::with_roots`]).
    #[must_use]
    pub fn with_roots(self, roots: Rooted) -> Self {
        Self { works: self.works.with_roots(roots), ..self }
    }

    /// One 240 Hz step: the machines read the ground and set their rows, the multibody world steps, the machines
    /// commit their changes, the terrain steps, and the cut soil goes to its machines.
    pub fn step(&mut self) -> SiteSplit {
        let start = Instant::now();
        self.works.before(&mut self.world);
        let solve = Instant::now();
        self.world.step();
        let solved = Instant::now();
        let ground = self.works.after(&mut self.world);
        self.works.drain();
        SiteSplit { physics: ms(solve, solved), terrain: ms(start, solve) + ms(solved, Instant::now()), ground }
    }

    /// One 60 fps frame: four steps.
    pub fn frame(&mut self) -> SiteSplit {
        let mut sum = SiteSplit::default();
        for _ in 0..4 {
            let s = self.step();
            sum.physics += s.physics;
            sum.terrain += s.terrain;
            sum.ground += s.ground;
        }
        sum
    }

    /// What its machines move that is no body of its world's, for a drawing.
    #[must_use]
    pub fn moving(&self) -> Moving {
        self.works.moving(&self.world)
    }

    /// The site's save: its multibody world's and its works' ([`Works::save`]).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the world: {e}"))?;
        part::write(&(&world, &self.works.save()?), "the site")
    }

    /// Reads [`Site::save`]'s bytes back into a site built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not a site's save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, works): (Vec<u8>, Vec<u8>) = part::read(bytes, "the site")?;
        self.world = World::restore(&world).map_err(|e| format!("reading the world: {e}"))?;
        self.works.load(&works)
    }

    /// The site's state hash: the multibody world's, the terrain's save, and each machine's own.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        self.works.mix(&mut h);
        h.finish()
    }
}
