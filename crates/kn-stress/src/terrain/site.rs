//! A terrain scene's world: the multibody world, the terrain, the weather and the machines working the ground,
//! stepped in the terrain step's phases (`terrain.md` §6.5) and timed by side.

use std::time::Instant;

use kn_physics::World;
use kn_terrain::Streamed;
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::Ledger;
use kn_terrain_world::World as Ground;
use kn_units::{Meters, Seconds};

use crate::Hasher;

/// A site's save as read back: its world's bytes, its terrain's, its weather and the soil no machine took.
type Kept = (Vec<u8>, Vec<u8>, Weather, Ledger);

/// A machine working the ground: a rig's bodies, rows and controls. Shared between threads (`Sync`) so a site can be
/// a resource of the terrain lab (`kn-lab-terrain`).
pub trait Machine: Send + Sync {
    /// Phase 1: its controls for the coming step, and its rows set from the ground.
    fn prepare(&mut self, world: &mut World, ground: &Ground);
    /// Phase 3: what it did to the ground over the step, as the terrain's commits.
    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>);
    /// Phase 4: takes in the soil the terrain cut for its tool numbered `id`; false, and nothing taken, where it has
    /// no such tool or cannot carry it.
    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool;
    /// The soil it carries.
    fn carried(&self) -> Ledger;
    /// Where it is in its work, for a person reading the bench.
    fn describe(&self) -> String;
    /// Adds its own state (its controls' place in their cycle) to a hash.
    fn hash(&self, h: &mut Hasher);
    /// Where it is on the ground (east, south), for a site that streams its ground (`terrain.md` §2.5); `None` for a
    /// machine that never leaves its site.
    fn place(&self, _world: &World) -> Option<(Meters, Meters)> {
        None
    }
}

/// One step's or frame's wall time by side, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SiteSplit {
    /// The multibody solve.
    pub physics: f64,
    /// Every terrain phase: the machines' reads and rows, their commits, the terrain step and the loads.
    pub terrain: f64,
    /// Of `terrain`, the terrain's own step: the commits applied, caving, relaxation, parcels and the weather.
    pub ground: f64,
}

/// A terrain scene.
pub struct Site {
    /// The multibody world.
    pub world: World,
    terrain: Terrain,
    weather: Weather,
    machines: Vec<Box<dyn Machine>>,
    /// Cut soil no machine took (none should be), kept so no tick is lost.
    held: Ledger,
    /// Loose soil laid on the ground when the scene was built, from no bank.
    placed: Ledger,
    commits: Vec<Commit>,
    /// Whether it keeps only the ground near its machines made, and the speed its weather's front moves east, m/s.
    streams: bool,
    drift: f64,
    /// What streaming has done so far.
    streamed: Streamed,
}

impl Site {
    /// A site of `world` and `terrain` under `weather`, worked by `machines`.
    #[must_use]
    pub fn new(world: World, terrain: Terrain, weather: Weather, machines: Vec<Box<dyn Machine>>) -> Self {
        Self {
            world,
            terrain,
            weather,
            machines,
            held: Ledger::default(),
            placed: Ledger::default(),
            commits: Vec::new(),
            streams: false,
            drift: 0.0,
            streamed: Streamed::default(),
        }
    }

    /// The same site keeping only the ground near its machines made (`Terrain::stream`), its weather's front moving
    /// east at `drift` m/s.
    #[must_use]
    pub fn streaming(self, drift: f64) -> Self {
        Self { streams: true, drift, ..self }
    }

    /// The same site, its weather's front moving east at `drift` m/s.
    #[must_use]
    pub fn drifting(self, drift: f64) -> Self {
        Self { drift, ..self }
    }

    /// What streaming has done so far: the regions brought back and put away.
    #[must_use]
    pub const fn streamed(&self) -> Streamed {
        self.streamed
    }

    /// The same site, `placed` loose soil having been laid on its ground from no bank when it was built.
    #[must_use]
    pub fn with_placed(self, placed: Ledger) -> Self {
        Self { placed, ..self }
    }

    /// The terrain.
    #[must_use]
    pub const fn terrain(&self) -> &Terrain {
        &self.terrain
    }

    /// The terrain, to lay the weather on (`kn_couple_weather::Feed`).
    pub fn terrain_mut(&mut self) -> &mut Terrain {
        &mut self.terrain
    }

    /// The weather its terrain steps under from now on: the weather's scenes set it each second from the weather
    /// over the site.
    pub fn set_weather(&mut self, weather: Weather) {
        self.weather = weather;
    }

    /// The machines.
    #[must_use]
    pub fn machines(&self) -> usize {
        self.machines.len()
    }

    /// One 240 Hz step: the machines read the ground and set their rows, the multibody world steps, the machines
    /// commit their changes, the terrain steps, and the cut soil goes to its machines.
    pub fn step(&mut self) -> SiteSplit {
        let start = Instant::now();
        if self.streams {
            let near: Vec<(Meters, Meters)> = self.machines.iter().filter_map(|m| m.place(&self.world)).collect();
            if let Ok(done) = self.terrain.stream(&near) {
                self.streamed.brought += done.brought;
                self.streamed.stowed += done.stowed;
            }
        }
        for m in &mut self.machines {
            m.prepare(&mut self.world, self.terrain.world());
        }
        let solve = Instant::now();
        self.world.step();
        let solved = Instant::now();
        let mut commits = core::mem::take(&mut self.commits);
        commits.clear();
        for m in &mut self.machines {
            m.commits(&mut self.world, self.terrain.world(), &mut commits);
        }
        let dt = Seconds::new(self.world.settings().step.value());
        let stepping = Instant::now();
        let _ = self.terrain.step(core::mem::take(&mut commits), &self.weather, dt);
        if let Some(front) = &mut self.weather.front {
            front.lead = Meters::new(front.lead.value() + self.drift * dt.value());
        }
        let stepped = Instant::now();
        self.commits = commits;
        for (id, mut soil) in self.terrain.take_cut() {
            for m in &mut self.machines {
                if soil.total() == 0 {
                    break;
                }
                let _ = m.fill(&mut self.world, id, &mut soil);
            }
            let _ = self.held.absorb(&mut soil);
        }
        let end = Instant::now();
        let ms = |a: Instant, b: Instant| b.duration_since(a).as_secs_f64() * 1e3;
        SiteSplit {
            physics: ms(solve, solved),
            terrain: ms(start, solve) + ms(solved, end),
            ground: ms(stepping, stepped),
        }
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

    /// Whether every tick is where it should be: the loose soil on the ground and in the air, the soil cut and not
    /// yet taken, what no machine took and what every machine carries, together, are exactly what the bank has lost
    /// (`World::dug`, worked out from the ground itself) and what was laid on the ground when the scene was built.
    #[must_use]
    pub fn balanced(&self) -> bool {
        let mut sum = self.terrain.world().total();
        let mut ok = sum.absorb(&mut self.held.clone());
        for (_, c) in self.terrain.cut() {
            ok &= sum.absorb(&mut c.clone());
        }
        for m in &self.machines {
            ok &= sum.absorb(&mut m.carried());
        }
        let Some(mut want) = self.terrain.world().dug() else { return false };
        ok &= want.absorb(&mut self.placed.clone());
        ok && sum == want
    }

    /// Each machine's own account of where it is in its work.
    #[must_use]
    pub fn describe(&self) -> Vec<String> {
        self.machines.iter().map(|m| m.describe()).collect()
    }

    /// The soil the bank has lost so far, in ticks.
    #[must_use]
    pub fn dug(&self) -> u64 {
        self.terrain.world().dug().map_or(0, |l| l.total())
    }

    /// The site's save: its multibody world's, its terrain's (the ground, the soil in flight, the cut not yet taken,
    /// the regions put away and the weather they missed), its weather and the soil no machine took (`terrain.md`
    /// §8 test 13). The machines' controls are not in it: like the stress scenes' (plan 1.06, `save.rs`), they are
    /// rigs built in code, and a copy built and stepped alike holds them already.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the world: {e}"))?;
        let terrain = self.terrain.save().map_err(|e| format!("saving the terrain: {e:?}"))?;
        kn_save::to_bytes(&(&world, &terrain, &self.weather, &self.held)).map_err(|e| format!("saving the site: {e}"))
    }

    /// Reads [`Site::save`]'s bytes back into a site built the same way: its world and terrain made afresh from them,
    /// the terrain over its own macro ground.
    ///
    /// # Errors
    ///
    /// Bytes that are not a site's save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, terrain, weather, held): Kept =
            kn_save::from_bytes(bytes).map_err(|e| format!("reading the site: {e}"))?;
        self.world = World::restore(&world).map_err(|e| format!("reading the world: {e}"))?;
        let ground = self.terrain.world().ground().clone();
        self.terrain = Terrain::restore(ground, &terrain).map_err(|e| format!("reading the terrain: {e:?}"))?;
        self.weather = weather;
        self.held = held;
        Ok(())
    }

    /// The site's state hash: the multibody world's, the terrain's save, and each machine's own.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        match self.terrain.save() {
            Ok(bytes) => {
                for chunk in bytes.chunks(8) {
                    let mut word = [0u8; 8];
                    for (w, b) in word.iter_mut().zip(chunk) {
                        *w = *b;
                    }
                    h.u64(u64::from_le_bytes(word));
                }
            }
            Err(_) => h.text("unsaved"),
        }
        for m in &self.machines {
            m.hash(&mut h);
        }
        h.finish()
    }
}
