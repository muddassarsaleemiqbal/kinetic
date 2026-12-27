//! A terrain scene's world: the multibody world, the terrain, the weather and the machines working the ground,
//! stepped in the terrain step's phases (`terrain.md` §6.5) and timed by side.

use std::time::Instant;

use rayon::prelude::*;

use kn_couple_machines::IntakeAir;
use kn_couple_terrain::{Boulders, Drainage, Rooted};
use kn_couple_traction::Decks;
use kn_dust::Cloud;
use kn_math::DVec3;
use kn_physics::{BodyId, Quicker, World};
use kn_terrain::Streamed;
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, TICK};
use kn_terrain_world::{CELL, CellPos, Design, PatchKey, Shore};
use kn_units::{Coulombs, Meters, Seconds};
use kn_weather_synoptic::Sample;

use crate::seen::{Moving, Rod};

use super::dusty::Dusty;
use super::spade;
use super::wells::{Pump, Wells};

pub(crate) mod far;
mod keep;
mod machine;
mod one;

pub use machine::{Machine, Trace};
pub use one::Site;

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
    /// The bodies of each of its machines, where they may have paces of their own (`site/far.rs`), and how many of the world's steps the
    /// one being made stands for, for each: 0 for one that sits it out.
    parts: Vec<Vec<BodyId>>,
    turns: Vec<u32>,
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
            parts: Vec::new(),
            turns: Vec::new(),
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
        self.take_turns(world);
        for n in self.lengths() {
            world.over(n, |world| self.look(world, n));
        }
        self.shore(world);
    }

    /// Has the machines whose coming step stands for `n` of the world's set their controls and rows.
    fn look(&mut self, world: &mut World, n: u32) {
        let ground = self.terrain.world();
        let mut machines = far::due(&mut self.machines, &self.turns, n);
        for m in &mut machines {
            match m.halved() {
                Some(half) => half.begin(world),
                None => m.prepare(world, ground),
            }
        }
        let seen: &World = world;
        let noted: Vec<_> =
            machines.par_iter_mut().with_max_len(1).map(|m| m.halved().map(|half| half.look(seen, ground))).collect();
        for (m, notes) in machines.iter_mut().zip(noted) {
            if let (Some(half), Some(notes)) = (m.halved(), notes) {
                world.take(notes);
                half.set(world, ground);
            }
        }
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
        let mut lists = Vec::with_capacity(self.machines.len());
        for n in self.lengths() {
            world.over(n, |world| self.tell(world, n, &mut lists, &mut commits));
        }
        if let Some(b) = &mut self.boulders {
            b.watch(lists.iter().flatten().chain(&commits));
        }
        let dt = Seconds::new(world.settings().step.value());
        let stepping = Instant::now();
        let _ = self.terrain.step_told(lists, core::mem::take(&mut commits), &self.weather, dt);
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

    /// What the machines whose step stood for `n` of the world's did to the ground: a list each of those in halves, the rest on `commits`.
    fn tell(&mut self, world: &mut World, n: u32, lists: &mut Vec<Vec<Commit>>, commits: &mut Vec<Commit>) {
        let ground = self.terrain.world();
        let mut machines = far::due(&mut self.machines, &self.turns, n);
        let seen: &World = world;
        let told: Vec<_> =
            machines.par_iter_mut().with_max_len(1).map(|m| m.halved().map(|half| half.tell(seen, ground))).collect();
        for (m, told) in machines.iter_mut().zip(told) {
            match told {
                Some(told) => {
                    lists.push(told);
                    if let Some(half) = m.halved() {
                        half.rest(world, ground, commits);
                    }
                }
                None => m.commits(world, ground, commits),
            }
        }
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
}

/// The time from `a` to `b`, ms.
fn ms(a: Instant, b: Instant) -> f64 {
    b.duration_since(a).as_secs_f64() * 1e3
}
