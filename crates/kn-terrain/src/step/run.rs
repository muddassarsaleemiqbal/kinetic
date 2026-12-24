//! The five phases of a terrain step (`terrain.md` §6.5).

use kn_terrain_soil::{Ledger, REFERENCE_WIDTH, SoilKind};
use kn_terrain_world::{
    Bearing, CELL, Caster, CellPos, FinePatch, MacroMap, ParcelId, PatchKey, Roof, SaveError, Shore, World,
    advance_parcels, bear_pass, cave_pass, relax_pass,
};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Pascals, Seconds};

use super::stream::Behind;
use crate::contact::bank_law;
use crate::weather::{Weather, weather_over, weather_tick};

/// Physics steps between two relaxation and caving ticks: 240 Hz to 60 Hz (`terrain.md` §4.3).
pub const RELAX_EVERY: u64 = 4;

/// Relaxation passes in each such tick (`terrain.md` §4.3).
pub const RELAX_PASSES: usize = 2;

/// Physics steps between two weather ticks of one patch: 240 Hz to 1 Hz (`terrain.md` §3.6).
pub const WEATHER_EVERY: u64 = 240;

/// How many turns of weather there are in a second: each patch takes its tick in its own ([`turn_of`]), so no one step pays for all the ground
/// (decisions §1272).
pub(super) const TURNS: u64 = WEATHER_EVERY / RELAX_EVERY;

/// The step of each [`RELAX_EVERY`] that a turn of weather runs in: half way between two in which soil settles.
const TURN_AT: u64 = RELAX_EVERY / 2;

/// The turn patch `key`'s weather comes in. Neighbours' keys follow one another, so what lies together is shared out over the turns.
pub(super) const fn turn_of(key: PatchKey) -> u64 {
    key.0 % TURNS
}

/// A tick of weather some of the ground has had: the weather, how long it lasted, and whose turn it was; every patch's in a wait.
pub(super) type Spell = (Weather, Seconds, Option<u64>);

/// The longest tick of weather in a wait, s.
const MINUTE: f64 = 60.0;

/// The density a wheel, a shoe or a foot treads a snow cover to (`terrain.md` §3.6: 550 to 700 kg/m³ under traffic).
pub const TRODDEN: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(550.0);

/// One change a body makes to the ground.
#[derive(Clone, Debug, PartialEq)]
pub enum Edit {
    /// Sets the bank at `cell` to `units` (40 µm units): a tool's cut or a fill.
    Bank {
        /// The cell.
        cell: CellPos,
        /// The bank's new height.
        units: i32,
    },
    /// Lowers the bank at `cell` by up to `units` (40 µm units), no deeper than bedrock, and keeps what comes out,
    /// to the tick, for the body that cut it ([`Terrain::take_cut`]): a tool's cut whose soil it carries away.
    Cut {
        /// The cell.
        cell: CellPos,
        /// How far down.
        units: i64,
    },
    /// Takes `part` (of 65,535) of the loose soil that stands over `floor` (40 µm units) off `cell`, and keeps it as [`Self::Cut`] does: a
    /// lip going through a heap.
    Scoop {
        /// The cell.
        cell: CellPos,
        /// The lip's height.
        floor: i64,
        /// How much of the cell it goes over.
        part: u16,
    },
    /// Moves the loose soil on `cell` that stands more than `leave` over the ground to `to`: a blade shoving its pile on
    /// (`terrain.md` §4.2 B).
    Shift {
        /// The cell it leaves.
        cell: CellPos,
        /// How deep a layer the blade passes over; nought or less moves it all.
        leave: Meters,
        /// The cell it goes to.
        to: CellPos,
    },
    /// Presses `cell` down to `floor` (40 µm units) under `pressure` (a wheel's, track shoe's, pad's or foot's rut,
    /// `terrain.md` §3.3): what stands above the floor is heaped beside it, `right` of 65,535 parts from the second
    /// berm cell outwards and the rest from the first ([`World::heap`]), and the cell remembers the pressure. The
    /// snow cover on it is trodden with it.
    Press {
        /// The cell.
        cell: CellPos,
        /// The rut's floor.
        floor: i64,
        /// The pressure on it.
        pressure: Pascals,
        /// The cells the heaps start from, on the line across the rut: left, then right.
        berms: [CellPos; 2],
        /// The right berm's share, of 65,535.
        right: u16,
    },
    /// Digs `cell` down to `floor` (40 µm units) as a slipping tread carries its soil out from under itself (`terrain.md`
    /// §3.3, slip-sinkage): what stands above the floor is heaped from `to` on, away from `cell` ([`World::heap`]), and
    /// the cell remembers `pressure`.
    Dig {
        /// The cell.
        cell: CellPos,
        /// The floor it is dug to.
        floor: i64,
        /// The pressure on it.
        pressure: Pascals,
        /// The first cell past the tread's end, where the soil comes out.
        to: CellPos,
    },
    /// Forgets the pressure `cell` has carried (its pre-consolidation, `terrain.md` §3.7): a ripper's shank or a
    /// plough's share broke the ground up.
    Loosen {
        /// The cell.
        cell: CellPos,
    },
    /// Makes ground of the loose soil lying on `cell`, tilled, at its loose density ([`World::till`]): what a tool
    /// broke and laid down, once it lies still.
    Till {
        /// The cell.
        cell: CellPos,
    },
    /// Makes ground of the loose soil lying on `cell` as a contact `breadth` broad comes onto it ([`World::tread_in`]).
    TreadIn {
        /// The cell.
        cell: CellPos,
        /// The contact's breadth.
        breadth: Meters,
    },
    /// Kneads the soil laid on `cell` through this step, `pressure` over a contact of `sides`: it packs as far as
    /// that load and its moisture allow ([`World::knead`]).
    Knead {
        /// The cell.
        cell: CellPos,
        /// The pressure on it.
        pressure: Pascals,
        /// The contact's length and width.
        sides: [Meters; 2],
    },
    /// Drops loose soil on `cell`.
    Deposit {
        /// The cell.
        cell: CellPos,
        /// Its soil.
        kind: SoilKind,
        /// Its ticks.
        ticks: u32,
    },
    /// Clears the snow cover at `cell` down to `leave` over the ground, dropping it loose on `to`: a blade's first work
    /// in the snow ([`World::clear_snow`]).
    Clear {
        /// The cell it leaves.
        cell: CellPos,
        /// How deep a cover the blade passes over.
        leave: Meters,
        /// The cell it goes to.
        to: CellPos,
    },
    /// Packs the snow cover at `cell` to `density` and polishes its top ([`World::pack_snow`]): a wheel's.
    Pack {
        /// The cell.
        cell: CellPos,
        /// The density it is left at, unless it is denser already.
        density: KilogramsPerCubicMeter,
        /// How much more of its top is polished to ice, of 255.
        glaze: u8,
    },
    /// Bears down on `cell` with `load` over a contact `breadth` broad through this step: what a face near it has to hold
    /// besides itself (`terrain.md` §4.3, edge failure under load). It changes nothing by itself.
    Bear {
        /// The cell under its middle.
        cell: CellPos,
        /// How hard it presses down.
        load: Newtons,
        /// The side of a square of its contact's area.
        breadth: Meters,
    },
    /// Throws loose soil into the air.
    Launch {
        /// Its soil.
        kind: SoilKind,
        /// Its ticks.
        ticks: u32,
        /// Where it starts: east, up, south.
        position: [Meters; 3],
        /// How fast it goes: east, up, south.
        velocity: [MetersPerSecond; 3],
    },
    /// Takes a parcel out of the air: what fell into a body that counts it as its own from now on.
    Catch {
        /// The cell under it.
        cell: CellPos,
        /// Its number.
        parcel: ParcelId,
    },
}

/// The least a contact's load has to be for a face to ask after it, N: ten kilograms.
const FELT: f64 = 98.0;

impl Edit {
    /// What a contact with its middle at `centre` and `area` m² of ground under it bears down with, `load` newtons:
    /// nothing worth a face's notice under ten kilograms.
    #[must_use]
    pub fn bears(centre: [Meters; 3], load: f64, area: f64) -> Option<Self> {
        let [x, _, z] = centre;
        let breadth = Meters::new(libm::sqrt(area.max(0.0)));
        (load > FELT).then(|| Self::Bear { cell: CellPos::under(x, z), load: Newtons::new(load), breadth })
    }

    /// The cell the edit is about: a launch's is the cell under its start.
    pub(super) fn cell(&self) -> CellPos {
        match self {
            Self::Bank { cell, .. }
            | Self::Cut { cell, .. }
            | Self::Scoop { cell, .. }
            | Self::Shift { cell, .. }
            | Self::Press { cell, .. }
            | Self::Dig { cell, .. }
            | Self::Loosen { cell }
            | Self::Till { cell }
            | Self::Clear { cell, .. }
            | Self::Pack { cell, .. }
            | Self::Bear { cell, .. }
            | Self::TreadIn { cell, .. }
            | Self::Knead { cell, .. }
            | Self::Deposit { cell, .. }
            | Self::Catch { cell, .. } => *cell,
            Self::Launch { position: [x, _, z], .. } => CellPos::under(*x, *z),
        }
    }
}

/// One body's edit, with the numbers that put it in order (`terrain.md` §6.5 phase 3: by patch, then body, then the
/// body's own sub-step or tooth).
#[derive(Clone, Debug, PartialEq)]
pub struct Commit {
    /// The body that made it.
    pub body: u32,
    /// Its order within the body.
    pub sub: u32,
    /// What it does.
    pub edit: Edit,
}

/// A terrain save: the step count, the world's save, the cut soil, the weather ticks run and their remembered weather.
type Saved = (u64, Vec<u8>, Vec<(u32, Ledger)>, u64, Vec<Spell>, u64);

/// What one step did.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepReport {
    /// Ticks of bank that caved off faces, of themselves or under a load.
    pub caved: u64,
    /// Loose blocks still settling after the step.
    pub settling: usize,
    /// Parcels that landed.
    pub landed: usize,
}

/// The terrain: its world, the count of steps run, and the soil cut for each body not yet taken away.
#[derive(Clone, Debug, PartialEq)]
pub struct Terrain {
    pub(super) world: World,
    step: u64,
    /// Each body's cut soil, by body.
    cut: Vec<(u32, Ledger)>,
    /// Weather ticks run so far.
    pub(super) ticks: u64,
    /// The weather of the last ticks, oldest first, back to the earliest a region put away has missed (streaming's
    /// catch-up, `terrain.md` §2.5); empty while no region is away.
    pub(super) history: Vec<Spell>,
    /// The regions brought back whose missed weather is still being run ([`Self::stream_on`]), in the order they came.
    pub(super) behind: Vec<Behind>,
    /// The loose snow [`Self::thaw`] has melted, ticks.
    pub(super) thawed: u64,
}

impl Terrain {
    /// Fresh terrain over `ground`.
    #[must_use]
    pub fn new(ground: MacroMap) -> Self {
        let (cut, history, behind) = (Vec::new(), Vec::new(), Vec::new());
        Self { world: World::new(ground), step: 0, cut, ticks: 0, history, behind, thawed: 0 }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Hands every loaded fine patch, in key order, to the weather to lay its snow depth and road film into
    /// (`kn-couple-weather`). Neither is kept in anything the step rebuilds.
    pub fn lay_weather(&mut self, mut lay: impl FnMut(PatchKey, &mut FinePatch)) {
        self.come_abreast();
        for key in self.world.patch_keys() {
            if let Some(patch) = self.world.patch_mut(key) {
                lay(key, patch);
            }
        }
    }

    /// Sets the plates that shore up faces from now on ([`World::set_shores`]): whoever holds them sets them before a
    /// step whenever they have moved.
    pub fn set_shores(&mut self, shores: Vec<Shore>) {
        self.world.set_shores(shores);
    }

    /// Sets what stands over the ground and keeps the weather off it from now on ([`World::set_roofs`]).
    pub fn set_roofs(&mut self, roofs: Vec<Roof>) {
        self.world.set_roofs(roofs);
    }

    /// Sets what throws its shadow on the ground from now on ([`World::set_casters`]).
    pub fn set_casters(&mut self, casters: Vec<Caster>) {
        self.world.set_casters(casters);
    }

    /// Sets the height of the water table under each patch from now on ([`World::set_tables`]).
    pub fn set_tables(&mut self, tables: Vec<(PatchKey, Meters)>) {
        self.world.set_tables(tables);
    }

    /// Steps run so far.
    #[must_use]
    pub const fn steps(&self) -> u64 {
        self.step
    }

    /// Runs one 240 Hz step of length `dt`. Phases 1 and 2 (reading patches and solving the bodies) belong to the
    /// coupling (plan 1.10), which hands their result here as `commits`:
    /// 3. the commits are put in order, by patch, body and sub-step, and applied;
    /// 4. every fourth step, faces cave and loose soil relaxes (two passes);
    /// 5. parcels fly and land, and each patch once a second, in a turn of its own, takes its tick of weather and
    ///    is baked, where it is dug, into the macro layer.
    ///
    /// The result is the same however `commits` arrives and on any number of threads.
    pub fn step(&mut self, mut commits: Vec<Commit>, weather: &Weather, dt: Seconds) -> StepReport {
        commits.sort_by_cached_key(|c| (PatchKey::of(c.edit.cell()), c.body, c.sub));
        // What bears on the ground is asked for in the steps that check its faces, so a contact gives its load in every step.
        let bears = |c: &Commit| match c.edit {
            Edit::Bear { cell, load, breadth } => Some(Bearing { cell, load, breadth }),
            _ => None,
        };
        let loads: Vec<Bearing> = commits.iter().filter_map(bears).collect();
        self.meet(&commits);
        for c in commits {
            self.apply(c, dt);
        }
        let mut report = StepReport::default();
        if self.step.is_multiple_of(RELAX_EVERY) {
            report.caved = cave_pass(&mut self.world).saturating_add(bear_pass(&mut self.world, &loads));
            for _ in 0..RELAX_PASSES {
                report.settling = relax_pass(&mut self.world);
            }
        }
        report.landed = advance_parcels(&mut self.world, dt);
        self.catch_up_strays();
        if self.step % RELAX_EVERY == TURN_AT {
            let turn = self.step % WEATHER_EVERY / RELAX_EVERY;
            // A patch's tick stands for every step since its last one.
            let tick = Seconds::new(dt.value() * 240.0);
            let mut keys = self.world.patch_keys();
            keys.retain(|&key| turn_of(key) == turn && !self.is_behind(key));
            let slumped = weather_over(&mut self.world, weather, tick, &keys);
            self.slump(&slumped);
            self.remember((*weather, tick, Some(turn)));
            self.world.bake_each(&keys);
        }
        self.catch_on();
        self.step = self.step.wrapping_add(1);
        report
    }

    /// Lets `dt` pass under `weather` and nothing else happen: its ground soaks, drains, dries, freezes and thaws, a minute at a
    /// time. What stands on it stays where it is (`kn_couple_terrain::Drainage::wait` lets it run off).
    pub fn wait(&mut self, weather: &Weather, dt: Seconds) {
        self.come_abreast();
        let mut left = dt.value();
        while left > 0.0 {
            let tick = Seconds::new(left.min(MINUTE));
            left -= MINUTE;
            let slumped = weather_tick(&mut self.world, weather, tick);
            self.slump(&slumped);
            self.remember((*weather, tick, None));
        }
        let keys = self.world.patch_keys();
        self.world.bake_each(&keys);
    }

    /// The soil cut so far for each body and not yet taken, by body: what a step's [`Edit::Cut`]s took from the bank,
    /// to the tick. The coupling takes it after every step into the bodies' loads.
    #[must_use]
    pub fn cut(&self) -> &[(u32, Ledger)] {
        &self.cut
    }

    /// Takes the soil cut for every body, by body, leaving none.
    pub fn take_cut(&mut self) -> Vec<(u32, Ledger)> {
        core::mem::take(&mut self.cut)
    }

    fn apply(&mut self, commit: Commit, dt: Seconds) {
        match commit.edit {
            Edit::Bank { cell, units } => self.world.set_bank(cell, units),
            Edit::Cut { cell, units } => self.cut_bank(commit.body, cell, units),
            Edit::Scoop { cell, floor, part } => {
                let out = self.world.scoop(cell, floor, part);
                if !self.keep(commit.body, out.map(u64::from)) {
                    self.world.deposit_all(cell, out.map(u64::from));
                }
            }
            Edit::Shift { cell, leave, to } => {
                let moved = self.world.skim_loose(cell, leave);
                self.world.deposit_all(to, moved.map(u64::from));
            }
            Edit::Press { cell, floor, pressure, berms: [left, right], right: share } => {
                self.world.pack_snow(cell, TRODDEN, 0);
                // The berms lie a cell's middle out from either edge of the contact.
                let [x, z] = [right.x - left.x, right.z - left.z].map(|n| i32::try_from(n).map_or(0.0, f64::from));
                let breadth = Meters::new((x.hypot(z) - 1.0).max(1.0) * CELL.value());
                let out = self.packing(cell, |world| world.press(cell, floor, (pressure, breadth)));
                if out == [0; 8] {
                    return;
                }
                let to_right =
                    out.map(|n| u64::try_from(u128::from(n) * u128::from(share) / 65_535).unwrap_or(n).min(n));
                let mut to_left = out;
                for (left, right) in to_left.iter_mut().zip(to_right) {
                    *left -= right;
                }
                let across = [right.x - left.x, right.z - left.z];
                self.world.heap(right, across, to_right);
                self.world.heap(left, across.map(|n| -n), to_left);
            }
            Edit::Dig { cell, floor, pressure, to } => {
                let out = self.packing(cell, |world| world.press(cell, floor, (pressure, CELL)));
                self.world.heap(to, [to.x - cell.x, to.z - cell.z], out);
            }
            Edit::Loosen { cell } => self.world.forget(cell),
            Edit::Till { cell } => self.world.till(cell),
            Edit::TreadIn { cell, breadth } => self.world.tread_in(cell, breadth),
            Edit::Knead { cell, pressure, sides } => {
                self.packing(cell, |world| world.knead(cell, (pressure, sides), dt));
            }
            Edit::Clear { cell, leave, to } => self.world.clear_snow(cell, leave, to),
            Edit::Pack { cell, density, glaze } => self.world.pack_snow(cell, density, glaze),
            Edit::Deposit { cell, kind, ticks } => self.world.deposit_wide(cell, kind, u64::from(ticks)),
            // The step hands the loads to the faces' check.
            Edit::Bear { .. } => {}
            Edit::Launch { kind, ticks, position, velocity } => {
                let _ = self.world.launch(kind, ticks, position, velocity);
            }
            Edit::Catch { parcel, .. } => {
                let _ = self.world.catch_parcel(parcel);
            }
        }
    }

    /// Does `press` to `cell`'s ground. Fill it packs is stiffer after, so the pressure the cell remembers is made over to stand for
    /// the depth it stood for: read through the denser fill's law as it was, each packing had the ground's memory shallower and
    /// what stood on it on fresh ground again, and a tyre fell through a ploughed field. Where the press goes through a layer, all of
    /// it pushed out, what the ground stands in is another soil, not the same one denser, and its memory stays the pressure it is.
    fn packing<T>(&mut self, cell: CellPos, press: impl FnOnce(&mut World) -> T) -> T {
        let law = |world: &World| bank_law(world, cell, world.solid_units(cell));
        let fill = |world: &World| {
            let layers = world.fill(cell);
            (layers.len(), layers.iter().map(|l| u64::from(l.ticks)).sum::<u64>())
        };
        let (layers, ticks) = fill(&self.world);
        // On native ground alone nothing grows denser, and its law is asked for by nobody.
        if layers == 0 {
            return press(&mut self.world);
        }
        let old = law(&self.world);
        let done = press(&mut self.world);
        let (left, still) = fill(&self.world);
        if left > 0 && (left == layers || still == ticks) {
            let new = law(&self.world);
            if new != old {
                self.world.remould(cell, |p| new.pressure(REFERENCE_WIDTH, old.sinkage(REFERENCE_WIDTH, p)));
            }
        }
        done
    }

    /// Lowers `cell` by up to `units` into `body`'s cut soil; a cell whose count would not fit the ledger is left as
    /// it is, so no tick is lost.
    fn cut_bank(&mut self, body: u32, cell: CellPos, units: i64) {
        let Some((lower, ticks)) = self.world.cut_ticks(cell, units) else { return };
        let Ok(bank) = i32::try_from(self.world.solid_units(cell) - lower) else { return };
        if self.keep(body, ticks) {
            self.world.set_bank(cell, bank);
        }
    }

    /// Puts `ticks` with what `body` has cut; false, and nothing kept, where its ledger would not hold them.
    fn keep(&mut self, body: u32, ticks: [u64; 8]) -> bool {
        let at = match self.cut.binary_search_by_key(&body, |(b, _)| *b) {
            Ok(at) => at,
            Err(at) => {
                self.cut.insert(at, (body, Ledger::default()));
                at
            }
        };
        let Some((_, held)) = self.cut.get_mut(at) else { return false };
        let mut more = *held;
        let fits = SoilKind::ALL.iter().zip(ticks).all(|(&k, n)| more.add(k, n));
        if fits {
            *held = more;
        }
        fits
    }

    /// The whole terrain, with its step count and the weather the regions put away have missed. A region still behind on its weather is saved
    /// up to date: it ends the same.
    ///
    /// # Errors
    /// Where the binary form fails.
    pub fn save(&self) -> Result<Vec<u8>, SaveError> {
        if !self.behind.is_empty() {
            let mut whole = self.clone();
            whole.come_abreast();
            whole.forget();
            return whole.save();
        }
        kn_save::to_bytes(&(self.step, self.world.save()?, &self.cut, self.ticks, &self.history, self.thawed))
            .map_err(SaveError::Form)
    }

    /// The terrain saved in `bytes`, over `ground`.
    ///
    /// # Errors
    /// Where the bytes are not a terrain save.
    pub fn restore(ground: MacroMap, bytes: &[u8]) -> Result<Self, SaveError> {
        let (step, world, cut, ticks, history, thawed): Saved = kn_save::from_bytes(bytes).map_err(SaveError::Form)?;
        Ok(Self { world: World::restore(ground, &world)?, step, cut, ticks, history, behind: Vec::new(), thawed })
    }
}
