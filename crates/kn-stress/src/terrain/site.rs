//! A terrain scene's world: the multibody world, the terrain, the weather and the machines working the ground,
//! stepped in the terrain step's phases (`terrain.md` §6.5) and timed by side.

use std::time::Instant;

use rayon::prelude::*;

use kn_couple_dust::{Dirt, Wheel};
use kn_couple_machines::IntakeAir;
use kn_couple_terrain::{Boulders, Bucket, Drainage, DrainageSaved, Rooted};
use kn_couple_traction::{Decks, Laid};
use kn_dust::Cloud;
use kn_math::DVec3;
use kn_physics::{BodyId, Quicker, World};
use kn_terrain::Streamed;
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, TICK};
use kn_terrain_world::{CELL, CellPos, Design, PatchKey, Shore, World as Ground};
use kn_units::{Coulombs, Meters, Seconds};
use kn_weather_synoptic::Sample;

use crate::Hasher;
use crate::save::part;
use crate::seen::{Moving, Rod};

use super::dusty::Dusty;
use super::halved::Halved;
use super::spade;
use super::wells::{Pump, Wells};

/// Works' save as read back: the terrain's bytes, each machine's, the weather, the soil no machine took and the soil
/// laid when they were built, what streaming has done, the water running over it, and the [`Rest`].
type Kept = (Vec<u8>, Vec<Vec<u8>>, Weather, [Ledger; 2], Streamed, Option<DrainageSaved>, Rest);
/// What only some works have: boulders, water under them, dust over them, roots.
type Rest = (Option<Boulders>, Option<Wells>, Option<Dusty>, Option<Rooted>);

/// A measured curve beside the one its law draws by hand: a Bevameter's pressure against its sinkage, its shear against
/// its travel.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Trace {
    /// What it is of.
    pub name: String,
    /// What lies along x and up y, with their units.
    pub axes: [&'static str; 2],
    /// The points measured, in the order they were.
    pub measured: Vec<[f64; 2]>,
    /// The law's curve, by hand.
    pub by_hand: Vec<[f64; 2]>,
}

/// A machine working the ground: a rig's bodies, rows and controls. Shared between threads (`Sync`) so a site can be
/// a resource of the terrain lab (`kn-lab-terrain`).
pub trait Machine: Send + Sync {
    /// Phase 1: its controls for the coming step, and its rows set from the ground.
    fn prepare(&mut self, world: &mut World, ground: &Ground);
    /// The paving that lies on the ground for the coming step, before [`Self::prepare`]: its wheels or tracks stand on that where it is under them. Asked only where
    /// there is some; a machine that stands on the ground beneath it all the same keeps off it.
    fn paved(&mut self, _: &mut World, _: &Laid) {}
    /// The plates it holds in the ground, that its faces do not cave across: none for most.
    fn shores(&self, _: &World) -> Vec<Shore> {
        Vec::new()
    }
    /// It in halves, where its step comes so: [`Self::prepare`] and [`Self::commits`] are then theirs together.
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        None
    }
    /// Phase 3: what it did to the ground over the step, as the terrain's commits.
    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>);
    /// Phase 4: takes in the soil the terrain cut for its tool numbered `id`; false, and nothing taken, where it has
    /// no such tool or cannot carry it.
    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool;
    /// The air its engine breathes from now on, where it has one.
    fn breathe(&mut self, _: &IntakeAir) {}
    /// `dt` of the weather `sample` on it, once a second: what its air filter draws in, where it has one.
    fn weathered(&mut self, _: &Sample, _: &World, _: Seconds) {}
    /// The soil it carries.
    fn carried(&self) -> Ledger;
    /// Its digging bucket, which small stones go into with the soil (`terrain.md` §3.9).
    fn bucket(&mut self) -> Option<&mut Bucket> {
        None
    }
    /// After a step: what it does to the `stones` of the ground, blow by blow, and the look it takes at them for the next.
    fn breaks(&mut self, _: &mut World, _: &mut Boulders) {}
    /// Where it is in its work, for a person reading the bench.
    fn describe(&self) -> String;
    /// What it has measured so far beside the hand formula, for an instrument that plots a curve.
    fn trace(&self) -> Option<Trace> {
        None
    }
    /// Its state as bytes, all the coming steps read of it: its rows, its tools and its controls' place in their
    /// cycle (the world and the terrain save their own).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save_state(&self) -> Result<Vec<u8>, String>;
    /// Reads [`Machine::save_state`]'s bytes back into a machine built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a machine's save.
    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String>;
    /// Adds its own state (its controls' place in their cycle) to a hash.
    fn hash(&self, h: &mut Hasher);
    /// A lightning flash of `charge` goes through it to the ground, `pick` choosing by which of its wheels: whether it did it
    /// harm. A machine that nothing of it can harm takes it so.
    fn struck(&mut self, _charge: Coulombs, _pick: u64) -> bool {
        false
    }
    /// Adds what it moves that is no body of the world's to `out`, for a drawing. Asked of every machine, with nothing to fall back on: one that
    /// had another inside it and passed all else on to that left its tracks undrawn.
    fn show(&self, world: &World, out: &mut Moving);
    /// Its wheels or tracks rolling on the ground now, whose dust the site raises where it is dry; none unless said.
    fn rolling(&self, _world: &World) -> Vec<Wheel> {
        Vec::new()
    }
    /// Its outside and the body it is on, for the site's dust to settle on and its rain to wash; none unless said.
    fn outside(&mut self) -> Option<(BodyId, &mut Dirt)> {
        None
    }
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

/// The works on a site: the terrain, the weather over it and the machines working it, everything a terrain scene
/// holds but its multibody world. Stepped round the world's own step ([`Works::before`], [`Works::after`]), so other
/// systems can share the world (`crate::shared`).
pub struct Works {
    terrain: Terrain,
    weather: Weather,
    machines: Vec<Box<dyn Machine>>,
    /// Cut soil no machine took (none should be), and what a person's spade holds, kept so no tick is lost.
    held: Ledger,
    /// Loose soil laid on the ground when the scene was built, from no bank.
    placed: Ledger,
    commits: Vec<Commit>,
    /// Whether it keeps only the ground near its machines made, and the speed its weather's front moves east, m/s.
    streams: bool,
    drift: f64,
    /// What streaming has done so far.
    streamed: Streamed,
    /// The water running over its ground, where it does.
    drainage: Option<Drainage>,
    /// The cells water is let out on, and how much on each a step, nm.
    springs: Vec<(CellPos, u32)>,
    /// The stones in its ground, where it has any.
    boulders: Option<Boulders>,
    /// The tree roots in it, where it has any.
    rooted: Option<Rooted>,
    /// The water under its ground and its pumps, where it has them.
    wells: Option<Wells>,
    /// The dust its machines and the wind raise, where it is kept.
    dusty: Option<Dusty>,
    /// The shape its ground is to be worked to, where it has one.
    design: Option<Design>,
    /// Whether [`Self::before`], and [`Self::after`] by which of the four steps from one settling of the soil to the next it is, are quicker here or on every thread.
    before: Quicker,
    after: [Quicker; 4],
}

/// A terrain scene: a multibody world and the works in it.
pub struct Site {
    /// The multibody world.
    pub world: World,
    works: Works,
}

impl Works {
    /// Works on `terrain` under `weather` by `machines`.
    #[must_use]
    pub fn new(terrain: Terrain, weather: Weather, machines: Vec<Box<dyn Machine>>) -> Self {
        Self {
            terrain,
            weather,
            machines,
            held: Ledger::default(),
            placed: Ledger::default(),
            commits: Vec::new(),
            streams: false,
            drift: 0.0,
            streamed: Streamed::default(),
            drainage: None,
            springs: Vec::new(),
            boulders: None,
            rooted: None,
            wells: None,
            dusty: None,
            design: None,
            before: Quicker::default(),
            after: [Quicker::default(); 4],
        }
    }

    /// The same works in a wind of `wind`, 10 m up, which with their machines raises dust off their dry ground.
    #[must_use]
    pub fn dusty(self, wind: DVec3) -> Self {
        Self { dusty: Some(Dusty::new(wind)), ..self }
    }

    /// The dust over them, where it is kept.
    #[must_use]
    pub fn dust(&self) -> Option<&Cloud> {
        self.dusty.as_ref().map(Dusty::cloud)
    }

    /// The same works, the water standing round the point `x` east and `z` south running over the ground.
    #[must_use]
    pub fn draining(self, x: Meters, z: Meters) -> Self {
        Self { drainage: Some(Drainage::new(x, z)), ..self }
    }

    /// The same works on ground whose water table stands at `table` round the point `x` east and `z` south, with `pumps` in its pits.
    #[must_use]
    pub fn watered(mut self, (x, z): (Meters, Meters), table: Meters, pumps: Vec<Pump>) -> Self {
        self.wells = Wells::new(&mut self.terrain, (x, z), table, pumps);
        self
    }

    /// The water under its ground, where it has any.
    #[must_use]
    pub const fn wells(&self) -> Option<&Wells> {
        self.wells.as_ref()
    }

    /// Starts its pumps, or stops them.
    pub fn pump(&mut self) {
        if let Some(w) = &mut self.wells {
            w.switch();
        }
    }

    /// The same works with `each` nm of water let out on `cell` every step, a ditch's or a hose's.
    #[must_use]
    pub fn pouring(mut self, cell: CellPos, each: u32) -> Self {
        self.springs.push((cell, each));
        self
    }

    /// The same works, what its bank lacks as it is built having been carted off to make room for something laid in it: the account of its soil begins with it.
    #[must_use]
    pub fn carted(mut self) -> Self {
        let there = self.terrain.world().total();
        let gone = self.terrain.world().dug().unwrap_or_default();
        for kind in SoilKind::ALL {
            let _ = self.held.add(kind, gone.ticks(kind).saturating_sub(there.ticks(kind)));
        }
        self
    }

    /// The same works with `boulders` in its ground.
    #[must_use]
    pub fn stony(self, boulders: Boulders) -> Self {
        Self { boulders: Some(boulders), ..self }
    }

    /// The stones in its ground, where it has any.
    #[must_use]
    pub const fn boulders(&self) -> Option<&Boulders> {
        self.boulders.as_ref()
    }

    /// The same works, to be worked to `design`.
    #[must_use]
    pub fn to_design(self, design: Option<Design>) -> Self {
        Self { design, ..self }
    }

    /// The shape its ground is to be worked to, where it has one.
    #[must_use]
    pub const fn design(&self) -> Option<&Design> {
        self.design.as_ref()
    }

    /// The same works with tree `roots` in its ground.
    #[must_use]
    pub fn with_roots(self, roots: Rooted) -> Self {
        Self { rooted: Some(roots), ..self }
    }

    /// The tree roots in its ground, where it has any.
    #[must_use]
    pub const fn rooted(&self) -> Option<&Rooted> {
        self.rooted.as_ref()
    }

    /// Moves the water on its ground for a step, where it runs, after [`Works::after`].
    pub fn drain(&mut self) {
        for &(cell, nm) in &self.springs {
            let stands = self.terrain.world().patch(PatchKey::of(cell)).and_then(|p| p.puddle_nm(cell)).unwrap_or(0);
            let _ = self.terrain.set_water(cell, stands.saturating_add(nm));
        }
        if let Some(w) = &mut self.wells {
            w.step(&mut self.terrain, Seconds::new(1.0 / 240.0));
        }
        if let Some(d) = &mut self.drainage {
            let _ = d.step(&mut self.terrain, &self.weather);
        }
    }

    /// Lets `dt` pass over its ground under its weather while its machines stand still: a time skip.
    pub fn wait(&mut self, dt: Seconds) {
        match &mut self.drainage {
            Some(d) => d.wait(&mut self.terrain, &self.weather, dt),
            None => self.terrain.wait(&self.weather, dt),
        }
        if let Some(w) = &mut self.wells {
            w.step(&mut self.terrain, dt);
        }
    }

    /// How much water stands and runs on its ground, m³, and how much soil hangs in it, kg, where water runs.
    #[must_use]
    pub fn water(&self) -> Option<(f64, f64)> {
        let run = self.drainage.as_ref()?;
        let ground = self.terrain.world();
        let deep: f64 = ground
            .patch_keys()
            .iter()
            .filter_map(|&k| ground.patch(k))
            .flat_map(|p| p.puddles())
            .map(|&nm| f64::from(nm))
            .sum();
        let hangs = run.carried().iter().map(|&n| f64::from(u32::try_from(n).unwrap_or(u32::MAX))).sum::<f64>();
        Some((deep * 1e-9 * CELL.value() * CELL.value(), hangs * TICK.value()))
    }

    /// The water running over its ground, where it does.
    #[must_use]
    pub const fn drainage(&self) -> Option<&Drainage> {
        self.drainage.as_ref()
    }

    /// The same works keeping only the ground near their machines made (`Terrain::stream`), its weather's front moving
    /// east at `drift` m/s.
    #[must_use]
    pub fn streaming(self, drift: f64) -> Self {
        Self { streams: true, drift, ..self }
    }

    /// The same works, its weather's front moving east at `drift` m/s.
    #[must_use]
    pub fn drifting(self, drift: f64) -> Self {
        Self { drift, ..self }
    }

    /// What streaming has done so far: the regions brought back and put away.
    #[must_use]
    pub const fn streamed(&self) -> Streamed {
        self.streamed
    }

    /// The same works, `placed` loose soil having been laid on its ground from no bank when it was built.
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

    /// The air its machines' engines breathe from now on.
    pub fn breathe(&mut self, air: &IntakeAir) {
        for machine in &mut self.machines {
            machine.breathe(air);
        }
    }

    /// `dt` of the weather `sample` on its machines in `world`, once a second.
    pub fn weathered(&mut self, sample: &Sample, world: &World, dt: Seconds) {
        for machine in &mut self.machines {
            machine.weathered(sample, world, dt);
        }
    }

    /// What its machines move that is no body of the world's, for a drawing.
    #[must_use]
    pub fn moving(&self, world: &World) -> Moving {
        let mut out = Moving::default();
        self.machines.iter().for_each(|m| m.show(world, &mut out));
        let roots = self.rooted.iter().flat_map(Rooted::roots);
        out.rods.extend(roots.map(|r| (Rod::Root, r.ends, 0.5 * (r.widths[0].value() + r.widths[1].value()))));
        // To the tenth of a millimetre: a part between ends that turn comes out another length by the last digit at each picture, and
        // each would be a shape of its own, made for that picture alone.
        for (_, size, _) in &mut out.pieces {
            *size = (*size * 1e4).round() * 1e-4;
        }
        out
    }

    /// The machines.
    #[must_use]
    pub fn machines(&self) -> usize {
        self.machines.len()
    }

    /// Digs a spade's stroke out from under the cell `at`, between two steps, and keeps the soil.
    pub fn dig(&mut self, at: CellPos) {
        spade::dig(&mut self.terrain, at, &mut self.held);
        if let Some(b) = &mut self.boulders {
            spade::blade(at).for_each(|cell| b.opened(cell));
        }
    }

    /// Lays a stroke's worth of the soil kept on the cell `at`, between two steps.
    pub fn lay(&mut self, at: CellPos) {
        spade::lay(&mut self.terrain, at, &mut self.held);
    }

    /// The soil kept: what the spade dug and has not laid, and what no machine took, kg.
    #[must_use]
    pub fn spare(&self) -> f64 {
        self.held.mass().value()
    }

    /// The cells water is let out on.
    pub fn springs(&self) -> impl Iterator<Item = CellPos> {
        self.springs.iter().map(|(cell, _)| *cell)
    }

    /// A lightning flash of `charge` on what stands at (`x`, `z`): the nearest machine within a metre takes it, by the wheel
    /// `pick` chooses. Whether one was harmed.
    pub fn strike(&mut self, world: &World, (x, z): (Meters, Meters), charge: Coulombs, pick: u64) -> bool {
        let off = |m: &dyn Machine| {
            let (mx, mz) = m.place(world)?;
            Some(kn_math::det::hypot(mx.value() - x.value(), mz.value() - z.value()))
        };
        let near = self.machines.iter_mut().filter_map(|m| Some((off(m.as_ref())?, m)));
        let nearest = near.min_by(|a, b| a.0.total_cmp(&b.0)).filter(|(d, _)| *d < 1.0);
        nearest.is_some_and(|(_, m)| m.struck(charge, pick))
    }

    /// Phase 1, before the world's step: the ground near the machines brought in, where the works stream it, and every
    /// machine's controls and rows set from the ground.
    pub fn before(&mut self, world: &mut World) {
        let mut way = self.before;
        way.run(|| self.set(world));
        self.before = way;
    }

    fn set(&mut self, world: &mut World) {
        if self.streams {
            let near: Vec<(Meters, Meters)> = self.machines.iter().filter_map(|m| m.place(world)).collect();
            if let Ok(done) = self.terrain.stream_on(&near) {
                self.streamed.brought += done.brought;
                self.streamed.stowed += done.stowed;
            }
        }
        self.commits.clear();
        if let Some(b) = &mut self.boulders {
            self.commits.extend(b.reach(world, self.terrain.world()));
            b.prepare(world, self.terrain.world());
        }
        if let Some(r) = &mut self.rooted {
            for bucket in self.machines.iter_mut().filter_map(|m| m.bucket()) {
                r.hold(world, self.terrain.world(), bucket);
            }
        }
        if let Some(b) = &self.boulders {
            let mut slabs = Decks::default();
            b.slabs().for_each(|s| slabs.add(s));
            if !slabs.bodies().is_empty() {
                let laid = slabs.look(world);
                self.machines.iter_mut().for_each(|m| m.paved(world, &laid));
            }
        }
        let ground = self.terrain.world();
        for m in &mut self.machines {
            match m.halved() {
                Some(half) => half.begin(world),
                None => m.prepare(world, ground),
            }
        }
        let seen: &World = world;
        self.machines.par_iter_mut().filter_map(|m| m.halved()).for_each(|half| half.look(seen, ground));
        self.machines.iter_mut().filter_map(|m| m.halved()).for_each(|half| half.set(world, ground));
        self.shore(world);
    }

    /// Tells the ground of every plate its machines hold in it.
    pub fn shore(&mut self, world: &World) {
        let shores: Vec<Shore> = self.machines.iter().flat_map(|m| m.shores(world)).collect();
        if !(shores.is_empty() && self.terrain.world().shores().is_empty()) {
            self.terrain.set_shores(shores);
        }
    }

    /// Phases 3 and 4, after the world's step: the machines commit their changes, the terrain steps, and the cut soil
    /// goes to its machines. The terrain's own step's time, ms.
    pub fn after(&mut self, world: &mut World) -> f64 {
        let at = usize::try_from(self.terrain.steps() % 4).unwrap_or(0);
        let mut way = self.after.get(at).copied().unwrap_or_default();
        let took = way.run(|| self.take(world));
        if let Some(slot) = self.after.get_mut(at) {
            *slot = way;
        }
        took
    }

    fn take(&mut self, world: &mut World) -> f64 {
        let mut commits = core::mem::take(&mut self.commits);
        let (seen, ground): (&World, &Ground) = (world, self.terrain.world());
        let told: Vec<_> =
            self.machines.par_iter_mut().map(|m| m.halved().map(|half| half.tell(seen, ground))).collect();
        for (m, told) in self.machines.iter_mut().zip(told) {
            match told {
                Some(told) => {
                    commits.extend(told);
                    if let Some(half) = m.halved() {
                        half.rest(world, ground, &mut commits);
                    }
                }
                None => m.commits(world, ground, &mut commits),
            }
        }
        if let Some(b) = &mut self.boulders {
            b.watch(&commits);
        }
        let dt = Seconds::new(world.settings().step.value());
        let stepping = Instant::now();
        let _ = self.terrain.step(core::mem::take(&mut commits), &self.weather, dt);
        if let Some(front) = &mut self.weather.front {
            front.lead = Meters::new(front.lead.value() + self.drift * dt.value());
        }
        let ground = ms(stepping, Instant::now());
        self.commits = commits;
        for (id, mut soil) in self.terrain.take_cut() {
            if let Some(b) = self.boulders.as_mut().filter(|b| b.id() == id) {
                let _ = b.fill(&mut soil);
            }
            for m in &mut self.machines {
                if soil.total() == 0 {
                    break;
                }
                let _ = m.fill(world, id, &mut soil);
            }
            let _ = self.held.absorb(&mut soil);
        }
        if let Some(b) = &mut self.boulders {
            for bucket in self.machines.iter_mut().filter_map(|m| m.bucket()) {
                b.ride(world, bucket);
            }
            for m in &mut self.machines {
                m.breaks(world, b);
            }
            let _ = b.sag(world);
        }
        if let Some(d) = &mut self.dusty {
            d.step(&self.terrain, &mut self.machines, world, (self.weather.rain, dt));
        }
        ground
    }

    /// Whether every tick is where it should be: the loose soil on the ground and in the air, the soil cut and not
    /// yet taken, what no machine took, what every machine carries, what its running water holds or took away and what
    /// was rock, together, are exactly what the bank has lost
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
        for ticks in self.drainage.iter().flat_map(|d| [d.carried(), d.left().soil]) {
            ok &= SoilKind::ALL.into_iter().zip(ticks).all(|(kind, n)| sum.add(kind, n));
        }
        for soil in self.boulders.iter().flat_map(|b| [b.held(), b.never()]) {
            ok &= sum.absorb(&mut soil.clone());
        }
        ok &= sum.add(SoilKind::Snow, self.terrain.thawed());
        let Some(mut want) = self.terrain.world().dug() else { return false };
        ok &= want.absorb(&mut self.placed.clone());
        ok && sum == want
    }

    /// The soil each machine carries.
    #[must_use]
    pub fn loads(&self) -> Vec<Ledger> {
        self.machines.iter().map(|m| m.carried()).collect()
    }

    /// Each machine's own account of where it is in its work.
    #[must_use]
    pub fn describe(&self) -> Vec<String> {
        self.machines.iter().map(|m| m.describe()).collect()
    }

    /// The curves its instruments have drawn so far.
    #[must_use]
    pub fn traces(&self) -> Vec<Trace> {
        self.machines.iter().filter_map(|m| m.trace()).collect()
    }

    /// Each machine's saved state, for a test.
    #[cfg(test)]
    pub(crate) fn states(&self) -> Vec<Vec<u8>> {
        self.machines.iter().filter_map(|m| m.save_state().ok()).collect()
    }

    /// The soil its machines carry, kg.
    #[must_use]
    pub fn carried(&self) -> f64 {
        self.machines.iter().map(|m| m.carried().mass().value()).sum()
    }

    /// The soil the bank has lost so far, in ticks.
    #[must_use]
    pub fn dug(&self) -> u64 {
        self.terrain.world().dug().map_or(0, |l| l.total())
    }

    /// The works' save: the terrain (the ground, the soil in flight, the cut not yet taken, the regions put away and
    /// the weather they missed), the weather, the soil no machine took and each machine's state (`terrain.md` §8
    /// test 13).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let terrain = self.terrain.save().map_err(|e| format!("saving the terrain: {e:?}"))?;
        let machines = self.machines.iter().map(|m| m.save_state()).collect::<Result<Vec<_>, _>>()?;
        let laid = [&self.held, &self.placed];
        let water = self.drainage.as_ref().map(Drainage::save);
        let whole = (
            &terrain,
            &machines,
            &self.weather,
            laid,
            &self.streamed,
            water,
            (&self.boulders, &self.wells, &self.dusty, &self.rooted),
        );
        part::write(&whole, "the works")
    }

    /// Reads [`Works::save`]'s bytes back into works built the same way: the terrain made afresh from them over its own
    /// macro ground.
    ///
    /// # Errors
    ///
    /// Bytes that are not such works' save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (terrain, machines, weather, [held, placed], streamed, water, (boulders, wells, dusty, rooted)): Kept =
            part::read(bytes, "the works")?;
        part::same("the machines", machines.len(), self.machines.len())?;
        let ground = self.terrain.world().ground().clone();
        self.terrain = Terrain::restore(ground, &terrain).map_err(|e| format!("reading the terrain: {e:?}"))?;
        for (machine, bytes) in self.machines.iter_mut().zip(&machines) {
            machine.load_state(bytes)?;
        }
        self.drainage = match water {
            Some(saved) => Some(Drainage::restore(&saved).ok_or("the save's running water is not this site's")?),
            None => None,
        };
        (self.weather, self.held, self.placed, self.streamed) = (weather, held, placed, streamed);
        (self.boulders, self.wells, self.dusty, self.rooted) = (boulders, wells, dusty, rooted);
        Ok(())
    }

    /// Adds the terrain's save and each machine's own state to a hash.
    pub fn mix(&self, h: &mut Hasher) {
        match self.terrain.save() {
            Ok(bytes) => h.bytes(&bytes),
            Err(_) => h.text("unsaved"),
        }
        for m in &self.machines {
            m.hash(h);
        }
        if let Some(b) = &self.boulders {
            match part::write(b, "the boulders") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
        if let Some(r) = &self.rooted {
            match part::write(r, "the roots") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
        if let Some(w) = &self.wells {
            match part::write(w, "the ground water") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
        if let Some(d) = &self.drainage {
            match part::write(&d.save(), "the running water") {
                Ok(bytes) => h.bytes(&bytes),
                Err(_) => h.text("unsaved"),
            }
        }
    }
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

/// The time from `a` to `b`, ms.
fn ms(a: Instant, b: Instant) -> f64 {
    b.duration_since(a).as_secs_f64() * 1e3
}
